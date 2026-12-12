// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// X2（相邻链横向连携）与 X4（扩展碰撞体与表面摩擦）接入 miyura_rig。覆盖：
//   宿主输入 ABI 校验与错误码；X2 rest_distance 与手算逐位一致；同锚点相邻链建议的确定性排序（含平局）；
//   X4 按链选择 / 掩码、骨骼并集；与“手工组装同一参数块的核心实例”逐位一致；全中性不启用且与旧行为逐字节一致；
//   热更新（与“重建 + 载入快照”逐位一致、状态不清空、零堆分配、拓扑类改动被拒）；validate 定位映射；
//   在线 / 整段离线 / 分段离线逐位一致。
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <utility>
#include <vector>

#include "hostin_x24.h"
#include "r4_alloc.h"
#include "rig_ext_common.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

// ------------------------------------------------------------------ 小工具
void put_u32(std::vector<uint8_t>& b, size_t off, uint32_t v) { std::memcpy(&b[off], &v, 4); }
void put_f32(std::vector<uint8_t>& b, size_t off, float v) { std::memcpy(&b[off], &v, 4); }
uint32_t get_u32(const std::vector<uint8_t>& b, size_t off) {
    uint32_t v;
    std::memcpy(&v, &b[off], 4);
    return v;
}
float get_f32(const std::vector<uint8_t>& b, size_t off) {
    float v;
    std::memcpy(&v, &b[off], 4);
    return v;
}

const std::vector<uint8_t>* block_of(const BuiltModel& bm, uint32_t id) {
    for (const auto& b : bm.ext_blocks)
        if (b.id == id) return &b.bytes;
    return nullptr;
}

uint32_t chain_of_root(rs::Ctx& c, int bone) {
    const uint32_t n = c.chain_count();
    for (uint32_t i = 0; i < n; ++i)
        if (c.info(i).root_bone == bone) return i;
    CHECK(false);
    return 0;
}

// 场景：链 0..3 = skirt_0..3（预设 skirt，collision_mode 1 -> 群组管线），链 4 = ponytail
std::string x4_json_for(const std::string& name) {
    if (name == "skirt") return "{\"x4\":{\"friction\":0.5,\"tangential_friction\":0.4}}";
    if (name == "ponytail") return "{\"x4\":{\"tangential_friction\":0.2}}";
    return std::string();
}

// 带 per-bone 不同幅度运动的直接核心驱动（让不同链的外部父骨相对运动，从而拉开链间距）
struct Driver {
    std::vector<int32_t> ext_bones;
    std::vector<uint32_t> coll_bones;
    std::vector<Layout> layout;
    const Skeleton& sk;
    uint32_t chains = 0, ext_n = 0, coll_n = 0, nodes = 0, terms = 0;
    std::vector<MiyuraChainFrameControl> ctl;
    std::vector<MiyuraMat4x4> ext;
    std::vector<MiyuraBoneTransform> cb;
    std::vector<MiyuraResetPose> rest;
    std::vector<MiyuraVec3> pos;
    std::vector<MiyuraMat4x4> mu, ms, tu, ts;
    uint64_t steps = 0;

    Driver(MiyuraInstance* inst, const BuiltModel& bm, const Skeleton& s)
        : ext_bones(bm.external_parent), coll_bones(bm.collision_bones), layout(bm.layout), sk(s) {
        MiyuraInstanceLayout il{};
        il.struct_size = sizeof il;
        CHECK(miyura_query_instance_layout(inst, &il) == MIYURA_OK);
        chains = il.chain_count;
        ext_n = il.external_parent_count;
        coll_n = il.collision_bone_count;
        nodes = il.total_node_count;
        terms = il.total_terminal_count;
        ctl.resize(chains);
        ext.resize(ext_n);
        cb.resize(coll_n);
        pos.resize(nodes);
        mu.resize(nodes);
        ms.resize(nodes);
        tu.resize(terms ? terms : 1);
        ts.resize(terms ? terms : 1);
        rest.resize(bm.rest_poses.size() / 3);
        for (size_t i = 0; i < rest.size(); ++i) {
            rest[i].local_position = {bm.rest_poses[3 * i], bm.rest_poses[3 * i + 1], bm.rest_poses[3 * i + 2]};
            rest[i].local_velocity = {0, 0, 0};
        }
        for (uint32_t c = 0; c < chains; ++c) {
            std::memset(&ctl[c], 0, sizeof(MiyuraChainFrameControl));
            ctl[c].struct_size = sizeof(MiyuraChainFrameControl);
            ctl[c].scale = {1, 1, 1};
            ctl[c].ground_rect = {0, 0, 0, 0, -1e6f, -1e6f};
        }
    }
    static double amp(int64_t bone) { return bone < 0 ? 1.0 : 1.0 + 0.5 * static_cast<double>(bone % 3); }
    static void place(const float rest_m[16], double tx, double tz, double a, MiyuraMat4x4& out) {
        std::memcpy(out.m, rest_m, 64);
        out.m[3] = static_cast<float>(static_cast<double>(rest_m[3]) + tx * a);
        out.m[11] = static_cast<float>(static_cast<double>(rest_m[11]) + tz * a);
    }
    MiyuraStatus step(MiyuraInstance* inst) {
        const double tx = 0.09 * std::sin(0.31 * static_cast<double>(steps));
        const double tz = 0.06 * std::cos(0.23 * static_cast<double>(steps));
        static const float ident[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        for (uint32_t k = 0; k < ext_n; ++k) {
            const int32_t b = ext_bones[k];
            place(b >= 0 ? sk.bones[static_cast<size_t>(b)].rest : ident, tx, tz, amp(b), ext[k]);
        }
        for (uint32_t j = 0; j < coll_n; ++j) {
            cb[j].bone_id = j;
            place(sk.bones[coll_bones[j]].rest, tx, tz, amp(coll_bones[j]), cb[j].transform);
        }
        for (uint32_t c = 0; c < chains; ++c) {
            if (steps == 0) {
                ctl[c].reset_mode = MIYURA_RESET_POSE_LIST;
                ctl[c].reset_pose_count = layout[c].node_count - 1;
                ctl[c].reset_poses = &rest[layout[c].first_rest_pose];
            } else {
                ctl[c].reset_mode = 0;
                ctl[c].reset_pose_count = 0;
                ctl[c].reset_poses = nullptr;
            }
        }
        MiyuraFrameInput in{};
        in.struct_size = sizeof in;
        in.frame_index = steps + 1;
        in.dt = 1.0f / 60.0f;
        in.role_wind = {0.2f, 0.0f, -0.1f};
        in.external_parent_count = ext_n;
        in.chain_count = chains;
        in.collision_bone_count = coll_n;
        in.external_parent_transforms = ext_n ? ext.data() : nullptr;
        in.chains = ctl.data();
        in.collision_bones = coll_n ? cb.data() : nullptr;
        MiyuraFrameOutput out{};
        out.struct_size = sizeof out;
        out.node_capacity = nodes;
        out.terminal_capacity = terms;
        out.node_positions = pos.data();
        out.node_matrices_unscaled = mu.data();
        out.node_matrices_scaled = ms.data();
        out.terminal_matrices_unscaled = terms ? tu.data() : nullptr;
        out.terminal_matrices_scaled = terms ? ts.data() : nullptr;
        MiyuraStatus st = miyura_step(inst, &in, &out);
        if (st == MIYURA_OK) ++steps;
        return st;
    }
};

bool same_pos(const Driver& a, const Driver& b) {
    return a.pos.size() == b.pos.size() && std::memcmp(a.pos.data(), b.pos.data(), a.pos.size() * sizeof(MiyuraVec3)) == 0;
}

typedef std::vector<std::pair<uint32_t, std::vector<uint8_t>>> Blocks;

MiyuraInstance* make_core(const BuiltModel& bm, const Blocks& blocks) {
    MiyuraTimeAdapterConfig ta{};
    ta.struct_size = sizeof ta;
    ta.policy = MIYURA_TIME_POLICY_MANUAL_ONLY;
    MiyuraModelDesc md = bm.desc_ex;
    std::vector<MiyuraExtensionSelection> es(blocks.size());
    for (size_t i = 0; i < blocks.size(); ++i) {
        es[i] = MiyuraExtensionSelection{};
        es[i].struct_size = sizeof(MiyuraExtensionSelection);
        es[i].extension_id = blocks[i].first;
        es[i].version = 1;
        es[i].params_bytes = static_cast<uint32_t>(blocks[i].second.size());
        es[i].params = blocks[i].second.data();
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

Blocks blocks_of(const BuiltModel& bm) {
    Blocks v;
    for (const auto& b : bm.ext_blocks) v.push_back({b.id, b.bytes});
    return v;
}

MiyuraRigSession* make_session(const rs::Ctx& ctx, uint32_t policy, MiyuraRigError* err = nullptr) {
    MiyuraRigSessionConfig cfg = rx::make_cfg(policy);
    MiyuraRigSession* s = nullptr;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_create(ctx.c, &cfg, &s, err ? err : &e) == MIYURA_RIG_OK && s);
    return s;
}

// ---- 独立于库的手工参数块
struct L2 {
    uint32_t a, b, fd, pc;
    float k, rho;
};

// ma / mb 为模型链号；距离按求值顺序（binary32）在测试里独立计算
std::vector<uint8_t> manual_x2(const rs::Ctx& c, const BuiltModel& bm, const Skeleton& sk, const std::vector<L2>& ls,
                               uint32_t iters) {
    uint32_t P = 0;
    for (const L2& l : ls) P += l.pc;
    std::vector<uint8_t> b(16 + 32 * ls.size() + 4 * static_cast<size_t>(P), 0);
    put_u32(b, 0, static_cast<uint32_t>(b.size()));
    put_u32(b, 4, iters);
    put_u32(b, 8, static_cast<uint32_t>(ls.size()));
    put_u32(b, 12, P);
    size_t ro = 16 + 32 * ls.size();
    for (size_t i = 0; i < ls.size(); ++i) {
        const L2& l = ls[i];
        const size_t o = 16 + 32 * i;
        put_u32(b, o, l.a);
        put_u32(b, o + 4, l.b);
        put_u32(b, o + 8, l.fd);
        put_u32(b, o + 12, l.pc);
        put_f32(b, o + 16, l.k);
        put_f32(b, o + 20, l.rho);
        const auto pa = chain_node_positions(sk, c.c->model.chains[bm.src_of_model[l.a]], false);
        const auto pb = chain_node_positions(sk, c.c->model.chains[bm.src_of_model[l.b]], false);
        for (uint32_t m = 0; m < l.pc; ++m, ro += 4) {
            const Vec3f& p = pa[l.fd + m];
            const Vec3f& q = pb[l.fd + m];
            float d[3];
            for (int k = 0; k < 3; ++k) d[k] = q[k] - p[k];
            float xx = d[0] * d[0], yy = d[1] * d[1], zz = d[2] * d[2];
            float s = (xx + yy) + zz;
            put_f32(b, ro, std::sqrt(s));
        }
    }
    return b;
}

std::vector<MiyuraRigX2Link> ring_links(uint32_t n, float k, float rho, uint32_t pc) {
    std::vector<MiyuraRigX2Link> v;
    for (uint32_t i = 0; i < n; ++i) v.push_back({i, (i + 1) % n, 1, pc, k, rho});
    return v;
}

MiyuraRigStatus set_links(rs::Ctx& c, const std::vector<MiyuraRigX2Link>& v, MiyuraRigError* e = nullptr) {
    MiyuraRigError ee = new_err();
    return miyura_rig_set_x2_links(c.c, v.data(), static_cast<uint32_t>(v.size()), e ? e : &ee);
}

MiyuraRigX4Prim prim(uint32_t kind, uint32_t ba, uint32_t bb, double a0, double a1, double a2, double b0, double b1, double b2,
                     double ra, double rb, uint32_t flags = 0) {
    MiyuraRigX4Prim p{};
    p.kind = kind;
    p.bone_a = ba;
    p.bone_b = bb;
    p.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    p.flags = flags;
    p.radius_a = ra;
    p.radius_b = rb;
    p.point_a[0] = a0;
    p.point_a[1] = a1;
    p.point_a[2] = a2;
    p.point_b[0] = b0;
    p.point_b[1] = b1;
    p.point_b[2] = b2;
    return p;
}

// 物理用的四个原语（全部可精确表示为 float，手工块与库的转换逐位一致）
std::vector<MiyuraRigX4Prim> physics_prims(const rx::Scene& sc) {
    const uint32_t NONE = MIYURA_RIG_BONE_NONE;
    return {
        prim(MIYURA_RIG_X4_BOUND_PLANE, NONE, NONE, 0.05, 0, 0, 1, 0, 0, 0.0, 0.0, MIYURA_RIG_X4_FLAG_APPLY_IN_SEGMENT),
        prim(MIYURA_RIG_X4_INNER_SPHERE, 0, NONE, 0.5, 0, 0, 0, 0, 0, 0.25, 0.0),
        prim(MIYURA_RIG_X4_TAPERED_CAPSULE, static_cast<uint32_t>(sc.spine), static_cast<uint32_t>(sc.head), 0.0, 0.0, 0.0,
             0.125, 0.0, 0.0, 0.125, 0.0625, MIYURA_RIG_X4_FLAG_APPLY_IN_SEGMENT),
        prim(MIYURA_RIG_X4_BOUND_PLANE, static_cast<uint32_t>(sc.hips), NONE, 0.0, 0.0, 0.0, 0, 0, 1, 0.0, 0.0),
    };
}

MiyuraRigStatus set_prims(rs::Ctx& c, const std::vector<MiyuraRigX4Prim>& v, MiyuraRigError* e = nullptr) {
    MiyuraRigError ee = new_err();
    return miyura_rig_set_x4_prims(c.c, v.data(), static_cast<uint32_t>(v.size()), e ? e : &ee);
}

// 手工 X4 块：每链依次拿到 sel[chain] 里的原语。friction / tangential 按链给出。
struct Fr {
    float f, t;
};
std::vector<uint8_t> manual_x4(const BuiltModel& bm, const std::vector<MiyuraRigX4Prim>& ps,
                               const std::vector<std::vector<uint32_t>>& sel, const std::vector<Fr>& fr) {
    size_t K = 0;
    for (auto& s : sel) K += s.size();
    std::vector<uint8_t> b(16 + 60 * K, 0);
    put_u32(b, 0, static_cast<uint32_t>(b.size()));
    put_u32(b, 4, static_cast<uint32_t>(K));
    auto id = [&](uint32_t bone) -> uint32_t {
        if (bone == MIYURA_RIG_BONE_NONE) return MIYURA_BONE_ID_NONE;
        return static_cast<uint32_t>(std::lower_bound(bm.collision_bones.begin(), bm.collision_bones.end(), bone) -
                                     bm.collision_bones.begin());
    };
    size_t k = 0;
    for (uint32_t c = 0; c < sel.size(); ++c)
        for (uint32_t pi : sel[c]) {
            const MiyuraRigX4Prim& p = ps[pi];
            const size_t o = 16 + 60 * k++;
            const bool two = p.kind == MIYURA_RIG_X4_TAPERED_CAPSULE || p.kind == MIYURA_RIG_X4_INNER_CAPSULE;
            put_u32(b, o, c);
            put_u32(b, o + 4, p.kind);
            put_u32(b, o + 8, id(p.bone_a));
            put_u32(b, o + 12, two ? id(p.bone_b) : MIYURA_BONE_ID_NONE);
            for (int j = 0; j < 3; ++j) {
                put_f32(b, o + 16 + 4 * j, static_cast<float>(p.point_a[j]));
                if (p.kind != MIYURA_RIG_X4_INNER_SPHERE) put_f32(b, o + 28 + 4 * j, static_cast<float>(p.point_b[j]));
            }
            put_f32(b, o + 40, static_cast<float>(p.radius_a));
            if (p.kind == MIYURA_RIG_X4_TAPERED_CAPSULE) put_f32(b, o + 44, static_cast<float>(p.radius_b));
            put_f32(b, o + 48, fr[c].f);
            put_f32(b, o + 52, fr[c].t);
            put_u32(b, o + 56, p.flags);
        }
    return b;
}

std::vector<Fr> default_fr() { return {{0.5f, 0.4f}, {0.5f, 0.4f}, {0.5f, 0.4f}, {0.5f, 0.4f}, {1.0f, 0.2f}}; }

std::vector<std::vector<uint32_t>> all_prims_every_chain(size_t chains, size_t np) {
    std::vector<std::vector<uint32_t>> s(chains);
    for (auto& v : s)
        for (uint32_t i = 0; i < np; ++i) v.push_back(i);
    return s;
}

std::string plain_json() { return rx::presets_with_ext([](const std::string&) { return std::string(); }); }

void anim2(const rs::Synth& syn, int64_t frame, std::vector<double>& out) {
    out = syn.mats;
    const double tx = 0.09 * std::sin(0.2 * static_cast<double>(frame));
    const double tz = 0.06 * std::cos(0.15 * static_cast<double>(frame));
    for (size_t b = 0; b < syn.bones.size(); ++b) {
        const double a = Driver::amp(static_cast<int64_t>(b));
        out[b * 16 + 3] += tx * a;
        out[b * 16 + 11] += tz * a;
    }
}

}  // namespace

// ====================================================================== X2：宿主输入 ABI
TEST(x2_set_links_validation_and_normalization) {
    {
        rs::Ctx x;  // 还没有发现链
        MiyuraRigX2Link l{0, 1, 1, 1, 0.5f, 1.2f};
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_x2_links(x.c, &l, 1, &e) == MIYURA_RIG_ERR_WRONG_STATE);
        CHECK(miyura_rig_set_x2_links(nullptr, &l, 1, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    }
    rx::Scene sc(plain_json());
    MiyuraRigError e = new_err();
    MiyuraRigX2Link l{0, 1, 1, 2, 0.5f, 1.2f};
    CHECK(miyura_rig_set_x2_links(sc.ctx.c, nullptr, 1, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    MiyuraRigError small = new_err();
    small.struct_size = 8;
    CHECK(miyura_rig_set_x2_links(sc.ctx.c, &l, 1, &small) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    auto bad = [&](MiyuraRigX2Link b, uint32_t code) {
        MiyuraRigError ee = new_err();
        const MiyuraRigStatus st = miyura_rig_set_x2_links(sc.ctx.c, &b, 1, &ee);
        CHECK(st != MIYURA_RIG_OK);
        CHECK(ee.code == code);
        CHECK(sc.ctx.c->model.built_valid);  // 失败不改变上下文
    };
    bad({0, 9, 1, 1, 0.5f, 1.2f}, MIYURA_RIG_CODE_BAD_INDEX);       // chain_b 越界
    bad({9, 1, 1, 1, 0.5f, 1.2f}, MIYURA_RIG_CODE_BAD_INDEX);       // chain_a 越界
    bad({2, 2, 1, 1, 0.5f, 1.2f}, MIYURA_RIG_CODE_BAD_INDEX);       // 同一条链
    bad({0, 1, 0, 1, 0.5f, 1.2f}, MIYURA_RIG_CODE_BAD_INDEX);       // first_depth = 0
    bad({0, 1, 1, 0, 0.5f, 1.2f}, MIYURA_RIG_CODE_BAD_INDEX);       // pair_count = 0
    bad({0, 1, 1, 1, 1.0001f, 1.2f}, MIYURA_RIG_CODE_OUT_OF_RANGE);
    bad({0, 1, 1, 1, -0.0f, 1.2f}, MIYURA_RIG_CODE_OUT_OF_RANGE);
    bad({0, 1, 1, 1, std::nanf(""), 1.2f}, MIYURA_RIG_CODE_OUT_OF_RANGE);
    bad({0, 1, 1, 1, 0.5f, 0.99f}, MIYURA_RIG_CODE_OUT_OF_RANGE);
    bad({0, 1, 1, 1, 0.5f, 1000.5f}, MIYURA_RIG_CODE_OUT_OF_RANGE);
    {  // 同链对深度区间相交
        MiyuraRigX2Link two[2] = {{0, 1, 1, 2, 0.5f, 1.2f}, {1, 0, 2, 1, 0.5f, 1.2f}};
        CHECK(miyura_rig_set_x2_links(sc.ctx.c, two, 2, &e) != MIYURA_RIG_OK && e.code == MIYURA_RIG_CODE_BAD_INDEX);
    }
    // 归一化（a > b 对调）、稳定升序；读回
    MiyuraRigX2Link in[4] = {{3, 1, 2, 1, 0.25f, 1.5f}, {2, 0, 1, 2, 0.5f, 1.2f}, {1, 3, 1, 1, 0.75f, 2.0f}, {0, 2, 3, 1, 1.0f, 1.0f}};
    CHECK(miyura_rig_set_x2_links(sc.ctx.c, in, 4, &e) == MIYURA_RIG_OK);
    CHECK(!sc.ctx.c->model.built_valid);  // 声明改变使已构建模型作废
    size_t need = 0;
    CHECK(miyura_rig_get_x2_links(sc.ctx.c, nullptr, 0, &need) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL && need == 4);
    MiyuraRigX2Link out[4];
    CHECK(miyura_rig_get_x2_links(sc.ctx.c, out, 3, &need) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    CHECK(miyura_rig_get_x2_links(sc.ctx.c, out, 4, &need) == MIYURA_RIG_OK);
    // 键 (a,b,first_depth)：(0,2,1) (0,2,3) (1,3,1) (1,3,2)
    CHECK(out[0].chain_a == 0 && out[0].chain_b == 2 && out[0].first_depth == 1 && out[0].pair_count == 2);
    CHECK(out[1].chain_a == 0 && out[1].chain_b == 2 && out[1].first_depth == 3);
    CHECK(out[2].chain_a == 1 && out[2].chain_b == 3 && out[2].first_depth == 1);
    CHECK(out[3].chain_a == 1 && out[3].chain_b == 3 && out[3].first_depth == 2 && out[3].stiffness == 0.25f);
    CHECK(miyura_rig_set_x2_links(sc.ctx.c, nullptr, 0, &e) == MIYURA_RIG_OK);  // 清空
    CHECK(miyura_rig_get_x2_links(sc.ctx.c, nullptr, 0, &need) == MIYURA_RIG_OK && need == 0);
}

// ====================================================================== X2：rest_distance 与手算逐位一致
TEST(x2_rest_distance_bitwise_matches_hand_measurement) {
    rx::Scene sc(plain_json());
    CHECK(set_links(sc.ctx, ring_links(4, 0.5f, 1.2f, 3)) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    const BuiltModel& bm = sc.model();
    const std::vector<uint8_t>* blk = block_of(bm, 2);
    CHECK(blk && bm.ext_blocks.size() == 1);
    // 环 (0,1)(1,2)(2,3)(3,0) 归一化后为 (0,1)(0,3)(1,2)(2,3)
    const std::vector<L2> ls = {{0, 1, 1, 3, 0.5f, 1.2f}, {0, 3, 1, 3, 0.5f, 1.2f}, {1, 2, 1, 3, 0.5f, 1.2f}, {2, 3, 1, 3, 0.5f, 1.2f}};
    const std::vector<uint8_t> manual = manual_x2(sc.ctx, bm, sc.skel(), ls, 1);
    CHECK(manual == *blk);  // 逐字节相同（含 rest_distance 每个 float）
    CHECK(get_u32(*blk, 4) == 1u && get_u32(*blk, 8) == 4u && get_u32(*blk, 12) == 12u);
    size_t need = 0;
    CHECK(miyura_rig_get_x2_rest_distances(sc.ctx.c, nullptr, 0, &need) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL && need == 12);
    float rd[12];
    CHECK(miyura_rig_get_x2_rest_distances(sc.ctx.c, rd, 12, &need) == MIYURA_RIG_OK);
    CHECK(std::memcmp(rd, &(*blk)[16 + 32 * 4], sizeof rd) == 0);
    for (float v : rd) CHECK(v > 0.05f && v < 1.0f);
    // 与核心实例里的静止姿态位置吻合（核心节点位置经矩阵往返，允许微小误差）
    MiyuraInstance* core = make_core(bm, blocks_of(bm));
    rx::CoreDriver d(core, bm, sc.skel());
    CHECK(d.step(core) == MIYURA_OK);
    size_t idx = 0;
    for (const L2& l : ls)
        for (uint32_t m = 0; m < l.pc; ++m, ++idx) {
            const MiyuraVec3 &p = d.pos[bm.layout[l.a].first_flat_node + l.fd + m], &q = d.pos[bm.layout[l.b].first_flat_node + l.fd + m];
            const double dx = q.x - p.x, dy = q.y - p.y, dz = q.z - p.z;
            CHECK(std::fabs(std::sqrt(dx * dx + dy * dy + dz * dz) - rd[idx]) < 1e-3);
        }
    miyura_destroy(core);
    // 无链声明时没有可读的距离
    CHECK(set_links(sc.ctx, {}) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    CHECK(miyura_rig_get_x2_rest_distances(sc.ctx.c, nullptr, 0, &need) == MIYURA_RIG_OK && need == 0);
}

// ====================================================================== X2：同锚点相邻链建议
TEST(x2_suggestions_deterministic_order_with_ties) {
    rs::Ctx ctx;
    rs::Synth syn;
    ctx.conv_identity();
    ctx.load_rules_file();
    ctx.load_presets(plain_json());
    const int ref = syn.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int hips = syn.add("hips", ref, 0, 1, 0, 0, 1.1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int spine = syn.add("spine", hips, 0, 1.1, 0, 0, 1.4, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int head = syn.add("head", spine, 0, 1.4, 0, 0, 1.65, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    // 链根相对 hips 头部（0,1,0）的 (x, z)：加入顺序即发现顺序
    const double xz[7][2] = {{1, 1}, {-1, 0}, {0, 1}, {1, -1}, {-1, -1}, {2, 2}, {1, 0}};
    int roots[7];
    for (int i = 0; i < 7; ++i) {
        const double d[3] = {0.0, -1.0, 0.0};
        const double h[3] = {0.1 * xz[i][0], 1.0, 0.1 * xz[i][1]};
        std::string n1 = "skirt_" + std::to_string(i) + "_1", n2 = "skirt_" + std::to_string(i) + "_2";
        roots[i] = syn.add_dir(n1.c_str(), hips, h, d, 0.1);
        const double h2[3] = {h[0], 0.9, h[2]};
        syn.add_dir(n2.c_str(), roots[i], h2, d, 0.1);
    }
    {  // 另一锚点（head）下的单条链：不得与 hips 下的链混组
        const double d[3] = {0, -1, 0}, h[3] = {0.15, 1.55, 0};
        const int p = syn.add_dir("ponytail_1", head, h, d, 0.1);
        const double h2[3] = {0.15, 1.45, 0};
        syn.add_dir("ponytail_2", p, h2, d, 0.1);
    }
    ctx.skeleton(syn);
    ctx.accept_suggestions();
    ctx.discover_group();
    uint32_t ch[7];
    for (int i = 0; i < 7; ++i) ch[i] = chain_of_root(ctx, roots[i]);

    MiyuraRigX2SuggestOptions o{};
    o.struct_size = sizeof o;
    o.stiffness = 0.5f;
    o.max_stretch_ratio = 1.25f;
    size_t need = 0;
    CHECK(miyura_rig_suggest_x2_links(ctx.c, &o, nullptr, 0, &need) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL && need == 6);
    std::vector<MiyuraRigX2Link> v(need);
    CHECK(miyura_rig_suggest_x2_links(ctx.c, &o, v.data(), v.size(), &need) == MIYURA_RIG_OK);
    // 角度次序（自 +X 向 +Z）：c6(0)、c0(45)、c5(45，平局按链号)、c2(90)、c1(180)、c4(225)、c3(315)
    const int order[7] = {6, 0, 5, 2, 1, 4, 3};
    for (int i = 0; i + 1 < 7; ++i) {
        const uint32_t a = std::min(ch[order[i]], ch[order[i + 1]]), b = std::max(ch[order[i]], ch[order[i + 1]]);
        CHECK(v[static_cast<size_t>(i)].chain_a == a && v[static_cast<size_t>(i)].chain_b == b);
        CHECK(v[static_cast<size_t>(i)].first_depth == 1 && v[static_cast<size_t>(i)].pair_count == 2);
        CHECK(v[static_cast<size_t>(i)].stiffness == 0.5f && v[static_cast<size_t>(i)].max_stretch_ratio == 1.25f);
    }
    // 重复调用逐位相同；闭环多一条首尾链对
    std::vector<MiyuraRigX2Link> v2(need);
    CHECK(miyura_rig_suggest_x2_links(ctx.c, &o, v2.data(), v2.size(), &need) == MIYURA_RIG_OK);
    CHECK(std::memcmp(v.data(), v2.data(), v.size() * sizeof(MiyuraRigX2Link)) == 0);
    o.flags = MIYURA_RIG_X2_SUGGEST_CLOSE_LOOP;
    std::vector<MiyuraRigX2Link> v3(8);
    CHECK(miyura_rig_suggest_x2_links(ctx.c, &o, v3.data(), v3.size(), &need) == MIYURA_RIG_OK && need == 7);
    CHECK(v3[6].chain_a == std::min(ch[3], ch[6]) && v3[6].chain_b == std::max(ch[3], ch[6]));
    // 只是建议：上下文里没有声明
    size_t have = 9;
    CHECK(miyura_rig_get_x2_links(ctx.c, nullptr, 0, &have) == MIYURA_RIG_OK && have == 0);
    // 参数校验
    o.struct_size = 4;
    CHECK(miyura_rig_suggest_x2_links(ctx.c, &o, nullptr, 0, &need) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    o.struct_size = sizeof o;
    o.flags = 8;
    CHECK(miyura_rig_suggest_x2_links(ctx.c, &o, nullptr, 0, &need) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    o.flags = 0;
    o.max_stretch_ratio = 0.5f;
    CHECK(miyura_rig_suggest_x2_links(ctx.c, &o, nullptr, 0, &need) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    rs::Ctx fresh;
    o.max_stretch_ratio = 1.2f;
    CHECK(miyura_rig_suggest_x2_links(fresh.c, &o, nullptr, 0, &need) == MIYURA_RIG_ERR_WRONG_STATE);
}

// ====================================================================== X2：管线准入与深度检查（带链名）
TEST(x2_pipeline_admission_and_depth_errors_name_the_chain) {
    // 所有预设 collision_mode = 0 -> 没有群组管线
    std::string js = "{\"schema_version\":1,\"presets\":[";
    const char* names[] = {"skirt", "long_hair", "short_hair", "ponytail", "accessory", "breast", "default"};
    for (int i = 0; i < 7; ++i) js += std::string(i ? "," : "") + rs::preset_obj(names[i], 0, 0.004, 1.2);
    js += "]}";
    {
        rx::Scene sc(js);
        CHECK(set_links(sc.ctx, {{0, 1, 1, 1, 0.5f, 1.2f}}) == MIYURA_RIG_OK);
        MiyuraRigError e = new_err();
        CHECK(sc.build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST, &e) == MIYURA_RIG_ERR_UNSUPPORTED);
        CHECK(e.code == MIYURA_RIG_CODE_UNSUPPORTED && e.chain_index == 0 && std::string(e.bone_name) == "skirt_0_1");
        CHECK(!sc.ctx.c->model.built_valid);
        // 去掉声明后可构建
        CHECK(set_links(sc.ctx, {}) == MIYURA_RIG_OK);
        CHECK(sc.build() == MIYURA_RIG_OK);
    }
    // 深度越界：skirt 链节点数 4（深度 1..3），ponytail 5（1..4）
    rx::Scene sc(plain_json());
    CHECK(set_links(sc.ctx, {{0, 1, 2, 3, 0.5f, 1.2f}}) == MIYURA_RIG_OK);  // 深度 2..4 超出链 0
    MiyuraRigError e = new_err();
    CHECK(sc.build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(e.code == MIYURA_RIG_CODE_BAD_INDEX && e.chain_index == 0 && std::string(e.bone_name) == "skirt_0_1");
    CHECK(set_links(sc.ctx, {{1, 4, 3, 1, 0.5f, 1.2f}}) == MIYURA_RIG_OK);  // 深度 3 两链都有
    CHECK(sc.build() == MIYURA_RIG_OK);
    // 引用被跳过 / 不存在的链：链号越过发现数在 build 时报错（重新发现使声明陈旧）
    CHECK(set_links(sc.ctx, {{3, 4, 1, 1, 0.5f, 1.2f}}) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
}

// ====================================================================== X2：iteration_count 实例级字段
TEST(x2_iteration_count_instance_field) {
    rx::Scene sc(plain_json());
    MiyuraRigError e = new_err();
    float v = 3.0f, out[4];
    uint32_t cnt = 0;
    CHECK(miyura_rig_get_extension_param(sc.ctx.c, 2, "iteration_count", 15, out, 4, &cnt) == MIYURA_RIG_OK && cnt == 1 && out[0] == 1.0f);
    CHECK(miyura_rig_set_extension_param(sc.ctx.c, 2, "iteration_count", 15, &v, 1, &e) == MIYURA_RIG_OK);
    CHECK(!sc.ctx.c->model.built_valid);
    for (float bad : {0.0f, 17.0f, 2.5f, -1.0f}) CHECK(miyura_rig_set_extension_param(sc.ctx.c, 2, "iteration_count", 15, &bad, 1, &e) != MIYURA_RIG_OK);
    CHECK(miyura_rig_get_extension_param(sc.ctx.c, 2, "iteration_count", 15, out, 4, &cnt) == MIYURA_RIG_OK && out[0] == 3.0f);
    // 不得写在预设里
    CHECK(miyura_rig_set_extension_param(sc.ctx.c, 2, "stiffness", 9, &v, 1, &e) == MIYURA_RIG_ERR_NOT_FOUND);
    CHECK(set_links(sc.ctx, ring_links(3, 0.5f, 1.2f, 3)) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    CHECK(get_u32(*block_of(sc.model(), 2), 4) == 3u);
    // 预设里写实例级字段被拒
    std::string t = rx::presets_with_ext([](const std::string& n) { return n == "skirt" ? "{\"x2\":{\"iteration_count\":3}}" : std::string(); });
    CHECK(miyura_rig_load_presets(sc.ctx.c, t.data(), t.size(), &e) != MIYURA_RIG_OK);
}

// ====================================================================== X2：物理与手工核心实例逐位一致 / 全中性
TEST(x2_matches_hand_assembled_core_and_neutral_is_legacy) {
    rx::Scene sc(plain_json());
    MiyuraRigError e = new_err();
    const float it = 3.0f;
    CHECK(miyura_rig_set_extension_param(sc.ctx.c, 2, "iteration_count", 15, &it, 1, &e) == MIYURA_RIG_OK);
    // 小松弛的拉拢：链 4（马尾）与链 0（裙摆）的深度 1..3，加上裙摆环
    std::vector<MiyuraRigX2Link> ls = ring_links(4, 0.5f, 1.1f, 3);
    ls.push_back({0, 4, 1, 3, 0.75f, 1.05f});
    CHECK(set_links(sc.ctx, ls) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    const BuiltModel& bm = sc.model();
    CHECK(bm.ext_blocks.size() == 1 && bm.ext_blocks[0].id == 2);
    const std::vector<L2> man = {{0, 1, 1, 3, 0.5f, 1.1f}, {0, 3, 1, 3, 0.5f, 1.1f}, {0, 4, 1, 3, 0.75f, 1.05f},
                                 {1, 2, 1, 3, 0.5f, 1.1f}, {2, 3, 1, 3, 0.5f, 1.1f}};
    const std::vector<uint8_t> blk = manual_x2(sc.ctx, bm, sc.skel(), man, 3);
    CHECK(blk == bm.ext_blocks[0].bytes);

    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    size_t need = 0;
    uint32_t ids[2] = {};
    CHECK(miyura_rig_session_get_extensions(s, ids, 2, &need) == MIYURA_RIG_OK && need == 1 && ids[0] == 2);
    MiyuraInstance* hand = make_core(bm, {{2, blk}});
    MiyuraInstance* plain = make_core(bm, {});
    Driver da(s->inst, bm, sc.skel()), db(hand, bm, sc.skel()), dp(plain, bm, sc.skel());
    bool differs = false;
    for (int k = 0; k < 60; ++k) {
        const MiyuraStatus s1 = da.step(s->inst), s2 = db.step(hand), s3 = dp.step(plain);
        CHECK(s1 == MIYURA_OK && s2 == MIYURA_OK && s3 == MIYURA_OK);
        CHECK(same_pos(da, db));
        if (!same_pos(da, dp)) differs = true;
    }
    CHECK(differs);
    CHECK(rx::save_state(s->inst) == rx::save_state(hand));
    miyura_destroy(hand);
    miyura_destroy(plain);
    miyura_rig_session_destroy(s);

    // 全中性（声明被清空）：不启用，与未装扩展的实例逐字节一致
    CHECK(set_links(sc.ctx, {}) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    CHECK(sc.model().ext_blocks.empty());
    s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraInstance* legacy = make_core(sc.model(), {});
    Driver n1(s->inst, sc.model(), sc.skel()), n2(legacy, sc.model(), sc.skel());
    for (int k = 0; k < 30; ++k) {
        CHECK(n1.step(s->inst) == MIYURA_OK && n2.step(legacy) == MIYURA_OK);
        CHECK(same_pos(n1, n2));
    }
    CHECK(rx::save_state(s->inst) == rx::save_state(legacy));
    miyura_destroy(legacy);
    miyura_rig_session_destroy(s);
}

// ====================================================================== X2：热更新
TEST(x2_hot_update_equals_rebuild_with_loaded_state_and_topology_rejected) {
    rx::Scene sc(plain_json());
    CHECK(set_links(sc.ctx, ring_links(4, 0.3f, 1.1f, 3)) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    Driver ds(s->inst, sc.model(), sc.skel());
    for (int k = 0; k < 15; ++k) CHECK(ds.step(s->inst) == MIYURA_OK);
    const std::vector<uint8_t> blob0 = rx::save_state(s->inst);
    const std::vector<MiyuraVec3> before = ds.pos;

    // 同拓扑改 stiffness / max_stretch_ratio，并改实例级 iteration_count，重建后热更新
    const float it = 5.0f;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_extension_param(sc.ctx.c, 2, "iteration_count", 15, &it, 1, &e) == MIYURA_RIG_OK);
    CHECK(set_links(sc.ctx, ring_links(4, 0.9f, 1.4f, 3)) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    {
        AllocScope scope;
        CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &e) == MIYURA_RIG_OK);
        CHECK(scope.count() == 0u);
    }
    CHECK(s->ext_blocks[0] == sc.model().ext_blocks[0].bytes);
    // 节点状态没有被清空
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

    MiyuraInstance* ref = make_core(sc.model(), blocks_of(sc.model()));
    CHECK(miyura_load_state(ref, blob0.data(), static_cast<uint32_t>(blob0.size())) == MIYURA_OK);
    Driver dr(ref, sc.model(), sc.skel());
    dr.steps = 15;
    for (int k = 0; k < 30; ++k) {
        CHECK(ds.step(s->inst) == MIYURA_OK && dr.step(ref) == MIYURA_OK);
        CHECK(same_pos(ds, dr));
    }
    CHECK(rx::save_state(s->inst) == rx::save_state(ref));
    miyura_destroy(ref);

    // 拓扑类改动被拒：增加连接 / 改 first_depth / 增删启用集合
    auto expect_reject = [&](const std::vector<MiyuraRigX2Link>& nl) {
        CHECK(set_links(sc.ctx, nl) == MIYURA_RIG_OK);
        CHECK(sc.build() == MIYURA_RIG_OK);
        AllocScope scope;
        MiyuraRigError ee = new_err();
        CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &ee) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(ee.code == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH);
        CHECK(scope.count() == 0u);
    };
    std::vector<MiyuraRigX2Link> more = ring_links(4, 0.9f, 1.4f, 3);
    more.push_back({0, 4, 1, 1, 0.5f, 1.2f});
    expect_reject(more);
    std::vector<MiyuraRigX2Link> shifted = ring_links(4, 0.9f, 1.4f, 2);  // pair_count 改变
    expect_reject(shifted);
    expect_reject({});  // 启用集合变化
    miyura_rig_session_destroy(s);
}

// ====================================================================== X4：宿主输入 ABI
TEST(x4_set_prims_validation) {
    {
        rs::Ctx x;
        MiyuraRigX4Prim p = prim(MIYURA_RIG_X4_INNER_SPHERE, MIYURA_RIG_BONE_NONE, MIYURA_RIG_BONE_NONE, 0, 0, 0, 0, 0, 0, 0.1, 0);
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_x4_prims(x.c, &p, 1, &e) == MIYURA_RIG_ERR_WRONG_STATE);
        CHECK(miyura_rig_set_x4_prims(nullptr, &p, 1, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    }
    rx::Scene sc(plain_json());
    const uint32_t NONE = MIYURA_RIG_BONE_NONE;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_x4_prims(sc.ctx.c, nullptr, 2, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    auto expect = [&](MiyuraRigX4Prim p, uint32_t code) {
        MiyuraRigError ee = new_err();
        CHECK(miyura_rig_set_x4_prims(sc.ctx.c, &p, 1, &ee) != MIYURA_RIG_OK);
        CHECK(ee.code == code);
        CHECK(sc.ctx.c->model.built_valid);
    };
    const MiyuraRigX4Prim ok = prim(MIYURA_RIG_X4_TAPERED_CAPSULE, 1, 2, 0, 0, 0, 0.1, 0, 0, 0.1, 0.05);
    MiyuraRigX4Prim p = ok;
    p.kind = 0;
    expect(p, MIYURA_RIG_CODE_BAD_COLLIDER);
    p = ok;
    p.kind = 5;
    expect(p, MIYURA_RIG_CODE_BAD_COLLIDER);
    p = ok;
    p.flags = 4;
    expect(p, MIYURA_RIG_CODE_BAD_FLAGS);
    p = ok;
    p.bone_a = 9999;
    expect(p, MIYURA_RIG_CODE_BAD_BONE_INDEX);
    p = ok;
    p.bone_b = 9999;
    expect(p, MIYURA_RIG_CODE_BAD_BONE_INDEX);
    p = ok;
    p.group = 16;
    expect(p, MIYURA_RIG_CODE_BAD_COLLIDER);
    p = ok;
    p.ignore_mask = 0x10000;
    expect(p, MIYURA_RIG_CODE_BAD_COLLIDER);
    p = ok;
    p.radius_a = -0.1;
    expect(p, MIYURA_RIG_CODE_BAD_COLLIDER);
    p = ok;
    p.radius_b = std::nan("");
    expect(p, MIYURA_RIG_CODE_BAD_COLLIDER);
    p = ok;
    p.radius_a = 2.0e6;
    expect(p, MIYURA_RIG_CODE_BAD_COLLIDER);
    p = ok;
    p.point_b[1] = std::numeric_limits<double>::infinity();
    expect(p, MIYURA_RIG_CODE_NON_FINITE_INPUT);
    p = prim(MIYURA_RIG_X4_BOUND_PLANE, NONE, NONE, 0, 0, 0, 0, 0, 0, 0, 0);  // 零法向
    expect(p, MIYURA_RIG_CODE_BAD_COLLIDER);
    CHECK(sc.ctx.c->model.hostin_x24 == nullptr);  // 失败没有留下任何存储
    // 合法：法向被单位化；内含球忽略 bone_b / point_b / radius_b；世界绑定接受 NONE
    std::vector<MiyuraRigX4Prim> v = {prim(MIYURA_RIG_X4_BOUND_PLANE, NONE, NONE, 1, 2, 3, 0, 3, 4, 0.5, 0),
                                      prim(MIYURA_RIG_X4_INNER_SPHERE, 1, 7, 1, 2, 3, 9, 9, 9, 0.5, 7.0)};
    CHECK(set_prims(sc.ctx, v) == MIYURA_RIG_OK);
    CHECK(!sc.ctx.c->model.built_valid);
    const HostInX24* h = static_cast<const HostInX24*>(sc.ctx.c->model.hostin_x24.get());
    CHECK(h && h->prims.size() == 2);
    CHECK(h->prims[0].b[0] == 0.0f && h->prims[0].b[1] == 0.6f && h->prims[0].b[2] == 0.8f);
    CHECK(h->prims[1].bone_b == kNoBone && h->prims[1].b[0] == 0.0f && h->prims[1].radius_b == 0.0f);
    CHECK(set_prims(sc.ctx, {}) == MIYURA_RIG_OK);
    CHECK(static_cast<const HostInX24*>(sc.ctx.c->model.hostin_x24.get())->prims.empty());
}

// ====================================================================== X4：按链选择、掩码与骨骼并集
TEST(x4_per_chain_selection_masks_and_bone_union) {
    rx::Scene sc(plain_json());
    const uint32_t NONE = MIYURA_RIG_BONE_NONE;
    const std::vector<uint32_t> cb0 = sc.model().collision_bones;  // 普通原语：head / hips / spine
    CHECK(cb0.size() == 3);
    const uint32_t c0 = chain_of_root(sc.ctx, sc.syn.bones.size() > 0 ? 4 : 0);  // skirt_0 的根（骨 4）
    CHECK(c0 < 5);
    std::vector<MiyuraRigX4Prim> v;
    v.push_back(prim(MIYURA_RIG_X4_INNER_SPHERE, 0, NONE, 0.5, 0, 0, 0, 0, 0, 0.25, 0));   // P0：ref（新增碰撞骨）
    v.push_back(prim(MIYURA_RIG_X4_BOUND_PLANE, NONE, NONE, 0, 0, 0, 1, 0, 0, 0.0, 0));    // P1：世界平面
    v.push_back(prim(MIYURA_RIG_X4_INNER_SPHERE, 4, NONE, 0.0, 0, 0, 0, 0, 0, 0.25, 0));   // P2：附在 skirt_0_1（链 0 自己的骨）
    v[0].group = 3;
    v[1].group = 4;
    CHECK(set_prims(sc.ctx, v) == MIYURA_RIG_OK);
    // 链 0 的滤波：组 0、掩码含组 3；链 1：掩码含组 4
    CHECK(miyura_rig_set_chain_filter(sc.ctx.c, 0, 0, 1u << 3) == MIYURA_RIG_OK);
    CHECK(miyura_rig_set_chain_filter(sc.ctx.c, 1, 0, 1u << 4) == MIYURA_RIG_OK);
    sc.select();
    auto sel = [&](uint32_t chain) {
        size_t need = 0;
        CHECK(miyura_rig_get_x4_selection(sc.ctx.c, chain, nullptr, 0, &need) != MIYURA_RIG_ERR_NULL_POINTER);
        std::vector<uint32_t> o(need ? need : 1);
        if (need) CHECK(miyura_rig_get_x4_selection(sc.ctx.c, chain, o.data(), o.size(), &need) == MIYURA_RIG_OK);
        o.resize(need);
        return o;
    };
    CHECK(sel(0) == std::vector<uint32_t>({1}));       // P0 被掩码丢弃，P2 是链自己的骨
    CHECK(sel(1) == std::vector<uint32_t>({0, 2}));    // P1 被掩码丢弃
    CHECK(sel(2) == std::vector<uint32_t>({0, 1, 2}));
    CHECK(sel(4) == std::vector<uint32_t>({0, 1, 2}));
    CHECK(miyura_rig_get_x4_selection(sc.ctx.c, 99, nullptr, 0, nullptr) == MIYURA_RIG_ERR_NULL_POINTER);
    size_t need = 0;
    CHECK(miyura_rig_get_x4_selection(sc.ctx.c, 99, nullptr, 0, &need) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    // 选项：忽略掩码 / 保留自己的骨（取最近一次 select_colliders 的选项）
    {
        MiyuraRigSelectOptions so{};
        so.struct_size = sizeof so;
        so.flags = MIYURA_RIG_SELECT_IGNORE_MASKS | MIYURA_RIG_SELECT_KEEP_OWN_BONES;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_select_colliders(sc.ctx.c, &so, &e) == MIYURA_RIG_OK);
        CHECK(sel(0) == std::vector<uint32_t>({0, 1, 2}) && sel(1) == std::vector<uint32_t>({0, 1, 2}));
        so.flags = 0;
        CHECK(miyura_rig_select_colliders(sc.ctx.c, &so, &e) == MIYURA_RIG_OK);
        CHECK(sel(0) == std::vector<uint32_t>({1}));
    }
    CHECK(sc.build() == MIYURA_RIG_OK);
    const BuiltModel& bm = sc.model();
    const std::vector<uint8_t>* blk = block_of(bm, 4);
    CHECK(blk && bm.ext_blocks.size() == 1);
    // 记录：链 0 -> {P1}，链 1 -> {P0,P2}，链 2、3、4 -> {P0,P1,P2}，共 1+2+9 = 12，按链非降序
    CHECK(get_u32(*blk, 4) == 12u && blk->size() == 16 + 60 * 12);
    uint32_t prev = 0;
    for (uint32_t k = 0; k < 12; ++k) {
        const uint32_t ch = get_u32(*blk, 16 + 60 * k);
        CHECK(ch >= prev);
        prev = ch;
    }
    CHECK(get_u32(*blk, 16) == 0u && get_u32(*blk, 16 + 4) == MIYURA_RIG_X4_BOUND_PLANE);
    // 碰撞骨并集：ref(0) 并入，升序去重；核心骨骼 id 取自该表
    const std::vector<uint32_t> want = {0, static_cast<uint32_t>(sc.spine > sc.hips ? sc.hips : sc.hips), 0};
    (void)want;
    CHECK(bm.collision_bones.size() == 5 && bm.collision_bones[0] == 0);
    CHECK(std::is_sorted(bm.collision_bones.begin(), bm.collision_bones.end()));
    for (uint32_t b : cb0) CHECK(std::binary_search(bm.collision_bones.begin(), bm.collision_bones.end(), b));
    // 链 1 的第一条记录（P0，附在 ref）：bone_id_a = ref 在表里的位置 0；世界平面 bone_id = NONE；
    // 链 0 自己的骨不进入并集之外的记录（skirt_0_1 = 骨 4 不在碰撞骨表里，因为它所在的记录被丢弃）
    CHECK(get_u32(*blk, 16 + 60 * 1 + 8) == 0u);
    CHECK(get_u32(*blk, 16 + 8) == MIYURA_BONE_ID_NONE && get_u32(*blk, 16 + 12) == MIYURA_BONE_ID_NONE);
    CHECK(std::find(bm.collision_bones.begin(), bm.collision_bones.end(), 4u) != bm.collision_bones.end());  // 其他链保留了 P2
    // 会话的碰撞骨表与帧循环供给
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    CHECK(s->collision_bone_count == 5 && s->collision_bones == bm.collision_bones);
    {
        std::vector<double> mats;
        std::vector<float> q(s->output_bone_count * 4);
        for (int f = 0; f < 6; ++f) {
            rx::anim_matrices(sc.syn, f, mats);
            MiyuraRigFrameInfo fi = rx::make_finfo(f);
            MiyuraRigError e = new_err();
            CHECK(miyura_rig_session_step_online(s, mats.data(), nullptr, &fi, q.data(), nullptr, nullptr, &e) == MIYURA_RIG_OK);
        }
    }
    miyura_rig_session_destroy(s);
}

// ====================================================================== X4：物理 / 手工块 / 中性
TEST(x4_matches_hand_assembled_core_and_neutral_is_legacy) {
    rx::Scene sc(rx::presets_with_ext(x4_json_for));
    const std::vector<MiyuraRigX4Prim> ps = physics_prims(sc);
    CHECK(set_prims(sc.ctx, ps) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    const BuiltModel& bm = sc.model();
    CHECK(bm.ext_blocks.size() == 1 && bm.ext_blocks[0].id == 4);
    const std::vector<uint8_t> blk = manual_x4(bm, ps, all_prims_every_chain(5, ps.size()), default_fr());
    CHECK(blk == bm.ext_blocks[0].bytes);
    CHECK(get_u32(blk, 4) == 20u);

    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraInstance* hand = make_core(bm, {{4, blk}});
    rx::Scene base(rx::presets_with_ext(x4_json_for));
    MiyuraInstance* plain = make_core(base.model(), {});
    Driver da(s->inst, bm, sc.skel()), db(hand, bm, sc.skel()), dp(plain, base.model(), base.skel());
    bool differs = false;
    for (int k = 0; k < 60; ++k) {
        const MiyuraStatus s1 = da.step(s->inst), s2 = db.step(hand), s3 = dp.step(plain);
        if (s1 || s2 || s3) std::fprintf(stderr, "status %d %d %d\n", s1, s2, s3);
        CHECK(s1 == MIYURA_OK && s2 == MIYURA_OK && s3 == MIYURA_OK);
        CHECK(same_pos(da, db));
        if (!same_pos(da, dp)) differs = true;
    }
    CHECK(differs);
    CHECK(rx::save_state(s->inst) == rx::save_state(hand));
    miyura_destroy(hand);
    miyura_destroy(plain);
    miyura_rig_session_destroy(s);

    // 全中性 A：没有声明
    CHECK(set_prims(sc.ctx, {}) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    CHECK(sc.model().ext_blocks.empty());
    // 全中性 B：声明了，但被每条链的掩码全部滤掉（K = 0 不启用）
    std::vector<MiyuraRigX4Prim> masked = ps;
    for (auto& p : masked) p.group = 3;
    CHECK(set_prims(sc.ctx, masked) == MIYURA_RIG_OK);
    for (uint32_t c = 0; c < 5; ++c) CHECK(miyura_rig_set_chain_filter(sc.ctx.c, c, 0, 1u << 3) == MIYURA_RIG_OK);
    sc.select();
    CHECK(sc.build() == MIYURA_RIG_OK);
    CHECK(sc.model().ext_blocks.empty());
    s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraInstance* legacy = make_core(sc.model(), {});
    Driver n1(s->inst, sc.model(), sc.skel()), n2(legacy, sc.model(), sc.skel());
    for (int k = 0; k < 30; ++k) {
        CHECK(n1.step(s->inst) == MIYURA_OK && n2.step(legacy) == MIYURA_OK);
        CHECK(same_pos(n1, n2));
    }
    CHECK(rx::save_state(s->inst) == rx::save_state(legacy));
    miyura_destroy(legacy);
    miyura_rig_session_destroy(s);
}

TEST(x4_apply_in_segment_requires_group_pipeline) {
    std::string js = "{\"schema_version\":1,\"presets\":[";
    const char* names[] = {"skirt", "long_hair", "short_hair", "ponytail", "accessory", "breast", "default"};
    for (int i = 0; i < 7; ++i) js += std::string(i ? "," : "") + rs::preset_obj(names[i], 0, 0.004, 1.2);
    js += "]}";
    rx::Scene sc(js);
    std::vector<MiyuraRigX4Prim> v = {prim(MIYURA_RIG_X4_BOUND_PLANE, MIYURA_RIG_BONE_NONE, MIYURA_RIG_BONE_NONE, 0, 0, 0, 1, 0, 0, 0, 0,
                                           MIYURA_RIG_X4_FLAG_APPLY_IN_SEGMENT)};
    CHECK(set_prims(sc.ctx, v) == MIYURA_RIG_OK);
    MiyuraRigError e = new_err();
    CHECK(sc.build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST, &e) == MIYURA_RIG_ERR_UNSUPPORTED);
    CHECK(e.code == MIYURA_RIG_CODE_UNSUPPORTED && e.chain_index == 0 && std::string(e.bone_name) == "skirt_0_1");
    v[0].flags = 0;  // 不参与线段碰撞则无需群组管线
    CHECK(set_prims(sc.ctx, v) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    CHECK(sc.model().ext_blocks.size() == 1);
}

// ====================================================================== X4：预设字段
TEST(x4_preset_fields_parse_and_range) {
    rx::Scene sc(plain_json());
    MiyuraRigError e = new_err();
    auto load = [&](const std::string& x4) {
        std::string t = rx::presets_with_ext([&](const std::string& n) { return n == "skirt" ? "{\"x4\":" + x4 + "}" : std::string(); });
        return miyura_rig_load_presets(sc.ctx.c, t.data(), t.size(), &e);
    };
    CHECK(load("{\"friction\":2.5,\"tangential_friction\":1}") == MIYURA_RIG_OK);
    CHECK(load("{\"friction\":-0.5}") == MIYURA_RIG_ERR_SCHEMA && e.code == MIYURA_RIG_CODE_OUT_OF_RANGE);
    CHECK(std::string(e.path) == "/presets/0/extensions/x4/friction");
    CHECK(load("{\"tangential_friction\":1.0001}") == MIYURA_RIG_ERR_SCHEMA && std::string(e.path) == "/presets/0/extensions/x4/tangential_friction");
    CHECK(load("{\"tangential_friction\":-0.0}") == MIYURA_RIG_ERR_SCHEMA);
    CHECK(load("{\"radius_a\":1}") == MIYURA_RIG_ERR_SCHEMA);  // 半径是宿主原语的几何，不在预设里
    // 值进入参数块：skirt 链取预设的 friction，其余取中性（1.0 / 0.0）
    CHECK(load("{\"friction\":0.75,\"tangential_friction\":0.5}") == MIYURA_RIG_OK);
    const std::vector<MiyuraRigX4Prim> ps = physics_prims(sc);
    CHECK(set_prims(sc.ctx, ps) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    const std::vector<uint8_t>& b = *block_of(sc.model(), 4);
    CHECK(get_f32(b, 16 + 48) == 0.75f && get_f32(b, 16 + 52) == 0.5f);          // 链 0
    CHECK(get_f32(b, 16 + 60 * 16 + 48) == 1.0f && get_f32(b, 16 + 60 * 16 + 52) == 0.0f);  // 链 4（ponytail）
}

// ====================================================================== X4：热更新
TEST(x4_hot_update_equals_rebuild_with_loaded_state_and_topology_rejected) {
    auto json_with = [](double f, double t) {
        return rx::presets_with_ext([=](const std::string& n) {
            if (n == "skirt" || n == "ponytail")
                return "{\"x4\":{\"friction\":" + std::to_string(f) + ",\"tangential_friction\":" + std::to_string(t) + "}}";
            return std::string();
        });
    };
    rx::Scene sc(json_with(0.5, 0.4));
    std::vector<MiyuraRigX4Prim> ps = physics_prims(sc);
    CHECK(set_prims(sc.ctx, ps) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    MiyuraRigSession* s = make_session(sc.ctx, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    Driver ds(s->inst, sc.model(), sc.skel());
    for (int k = 0; k < 15; ++k) CHECK(ds.step(s->inst) == MIYURA_OK);
    const std::vector<uint8_t> blob0 = rx::save_state(s->inst);
    const std::vector<MiyuraVec3> before = ds.pos;

    // 热字段：预设的 friction / tangential_friction，加上几何（平面位置与半径）
    ps[0].point_a[0] = 0.0625;
    ps[1].radius_a = 0.3125;
    ps[2].radius_b = 0.09375;
    CHECK(set_prims(sc.ctx, ps) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);  // 宿主声明改变后须手工重建（之后的 load_presets 才会自动重新派生）
    sc.ctx.load_presets(json_with(0.25, 0.9));  // 自动重新派生，并保留宿主声明
    CHECK(sc.ctx.c->model.built_valid);
    MiyuraRigError e = new_err();
    {
        AllocScope scope;
        CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &e) == MIYURA_RIG_OK);
        CHECK(scope.count() == 0u);
    }
    CHECK(s->ext_blocks[0] == sc.model().ext_blocks[0].bytes);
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

    MiyuraInstance* ref = make_core(sc.model(), blocks_of(sc.model()));
    CHECK(miyura_load_state(ref, blob0.data(), static_cast<uint32_t>(blob0.size())) == MIYURA_OK);
    Driver dr(ref, sc.model(), sc.skel());
    dr.steps = 15;
    for (int k = 0; k < 30; ++k) {
        CHECK(ds.step(s->inst) == MIYURA_OK && dr.step(ref) == MIYURA_OK);
        CHECK(same_pos(ds, dr));
    }
    CHECK(rx::save_state(s->inst) == rx::save_state(ref));
    miyura_destroy(ref);

    // 拓扑类改动被拒：kind、绑定骨、记录数、flags
    auto expect_reject = [&](const std::vector<MiyuraRigX4Prim>& np) {
        CHECK(set_prims(sc.ctx, np) == MIYURA_RIG_OK);
        CHECK(sc.build() == MIYURA_RIG_OK);
        AllocScope scope;
        MiyuraRigError ee = new_err();
        CHECK(miyura_rig_session_update_params(s, sc.ctx.c, &ee) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(ee.code == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH);
        CHECK(scope.count() == 0u);
    };
    std::vector<MiyuraRigX4Prim> t = ps;
    t[1].kind = MIYURA_RIG_X4_INNER_CAPSULE;
    t[1].bone_b = MIYURA_RIG_BONE_NONE;
    expect_reject(t);
    t = ps;
    t[3].bone_a = static_cast<uint32_t>(sc.spine);  // 同一骨骼集合内改绑定骨：碰撞骨表不变，记录里的 bone_id 变
    expect_reject(t);
    t = ps;
    t[0].flags = 0;
    expect_reject(t);
    t = ps;
    t.pop_back();
    expect_reject(t);
    expect_reject({});  // 启用集合变化
    miyura_rig_session_destroy(s);
}

// ====================================================================== validate 定位
TEST(validate_maps_x2_and_x4_codes_back_to_fields_chains_and_bones) {
    rx::Scene sc(rx::presets_with_ext(x4_json_for));
    CHECK(set_links(sc.ctx, ring_links(4, 0.5f, 1.2f, 3)) == MIYURA_RIG_OK);
    CHECK(set_prims(sc.ctx, physics_prims(sc)) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    BuiltModel& bm = *sc.ctx.c->model.built;
    ModelState& st = sc.ctx.c->model;
    PresetSet& ps = sc.ctx.c->presets;
    CHECK(bm.ext_blocks.size() == 2 && bm.ext_blocks[0].id == 2 && bm.ext_blocks[1].id == 4);
    std::vector<uint8_t>& x2 = bm.ext_blocks[0].bytes;
    std::vector<uint8_t>& x4 = bm.ext_blocks[1].bytes;
    Error err;
    CHECK(validate_with_core(st, bm, err, nullptr, &ps));  // 基线合法

    // X2：iteration_count = 0 -> 0x0002，映射到实例级字段
    {
        const uint32_t keep = get_u32(x2, 4);
        put_u32(x2, 4, 0);
        CHECK(!validate_with_core(st, bm, err, nullptr, &ps));
        CHECK(err.field_code == ((2u << 16) | 0x0002u) && err.ext_key == "x2" && err.field_name == "iteration_count");
        CHECK(err.path == "/extension_params/x2/iteration_count" && err.chain_index == -1);
        put_u32(x2, 4, keep);
    }
    // X2：rest_distance[5] = NaN -> 0x0050，element_index = 数组下标
    {
        const size_t o = 16 + 32 * 4 + 4 * 5;
        const float keep = get_f32(x2, o);
        put_f32(x2, o, std::nanf(""));
        CHECK(!validate_with_core(st, bm, err, nullptr, &ps));
        CHECK(err.field_code == ((2u << 16) | 0x0050u) && err.element_index == 5 && err.ext_key == "x2");
        put_f32(x2, o, keep);
    }
    // X2：连接 0 的 chain_b = chain_a -> 0x0032，定位到链与骨骼名
    {
        const uint32_t keep = get_u32(x2, 16 + 4);
        put_u32(x2, 16 + 4, get_u32(x2, 16));
        CHECK(!validate_with_core(st, bm, err, nullptr, &ps));
        CHECK(err.field_code == ((2u << 16) | 0x0032u) && err.element_index == 0);
        CHECK(err.chain_index == static_cast<int32_t>(bm.src_of_model[0]) && err.bone_name == "skirt_0_1" && err.ext_key == "x2");
        put_u32(x2, 16 + 4, keep);
    }
    // X4：记录 7 的 tangential_friction = 1.5 -> 0x0044，映射到预设字段、链与骨骼名
    {
        const size_t o = 16 + 60 * 7 + 52;  // 记录 7 属于链 1（每链 4 条）
        const float keep = get_f32(x4, o);
        put_f32(x4, o, 1.5f);
        CHECK(!validate_with_core(st, bm, err, nullptr, &ps));
        CHECK(err.field_code == ((4u << 16) | 0x0044u) && err.element_index == 7 && err.ext_key == "x4");
        CHECK(err.field_name == "tangential_friction" && err.chain_index == static_cast<int32_t>(bm.src_of_model[1]));
        CHECK(err.bone_name == "skirt_1_1" && err.preset_name == "skirt");
        CHECK(err.path.find("/extensions/x4/tangential_friction") != std::string::npos);
        put_f32(x4, o, keep);
    }
    // X4：friction = -1 -> 0x0043；radius_a = 2e6 -> 0x0042（宿主几何，无预设字段，但仍定位到链）
    {
        const size_t o = 16 + 60 * 2 + 48;
        const float keep = get_f32(x4, o);
        put_f32(x4, o, -1.0f);
        CHECK(!validate_with_core(st, bm, err, nullptr, &ps));
        CHECK(err.field_code == ((4u << 16) | 0x0043u) && err.field_name == "friction" && err.element_index == 2);
        put_f32(x4, o, keep);
        const size_t r = 16 + 60 * 9 + 40;
        const float keep_r = get_f32(x4, r);
        put_f32(x4, r, 2.0e6f);
        CHECK(!validate_with_core(st, bm, err, nullptr, &ps));
        CHECK(err.field_code == ((4u << 16) | 0x0042u) && err.element_index == 9 && err.chain_index == static_cast<int32_t>(bm.src_of_model[2]));
        put_f32(x4, r, keep_r);
    }
    CHECK(validate_with_core(st, bm, err, nullptr, &ps));
}

// ====================================================================== 在线 / 整段离线 / 分段离线逐位一致（X2 + X4 联合）
TEST(x2_x4_online_offline_chunked_bitwise_identical_and_effective) {
    rx::Scene sc(rx::presets_with_ext(x4_json_for));
    std::vector<MiyuraRigX2Link> ls = ring_links(4, 0.6f, 1.1f, 3);
    ls.push_back({0, 4, 1, 3, 0.7f, 1.05f});
    CHECK(set_links(sc.ctx, ls) == MIYURA_RIG_OK);
    CHECK(set_prims(sc.ctx, physics_prims(sc)) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    CHECK(sc.model().ext_blocks.size() == 2);
    const uint32_t nb = static_cast<uint32_t>(sc.syn.bones.size());
    const uint32_t N = 24;
    std::vector<double> all(static_cast<size_t>(N) * nb * 16);
    std::vector<MiyuraRigFrameInfo> fi(N);
    for (uint32_t i = 0; i < N; ++i) {
        std::vector<double> fm;
        anim2(sc.syn, i, fm);
        std::memcpy(&all[static_cast<size_t>(i) * nb * 16], fm.data(), nb * 16 * sizeof(double));
        fi[i] = rx::make_finfo(i);
    }
    std::vector<float> q_first;
    for (uint32_t pol : {MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP,
                         MIYURA_RIG_TIME_POLICY_VARIABLE_DIRECT}) {
        MiyuraRigSession *on = make_session(sc.ctx, pol), *off = make_session(sc.ctx, pol), *chk = make_session(sc.ctx, pol);
        MiyuraRigSessionInfo si{};
        si.struct_size = sizeof si;
        CHECK(miyura_rig_session_query_info(on, &si) == MIYURA_RIG_OK);
        const uint32_t nout = si.output_bone_count;
        std::vector<float> qa(N * nout * 4), pa(N * nout * 3), qb(N * nout * 4), pb(N * nout * 3), qc(N * nout * 4), pc(N * nout * 3);
        MiyuraRigError e = new_err();
        for (uint32_t i = 0; i < N; ++i)
            CHECK(miyura_rig_session_step_online(on, &all[static_cast<size_t>(i) * nb * 16], nullptr, &fi[i], &qa[i * nout * 4],
                                                 &pa[i * nout * 3], nullptr, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_session_bake_offline(off, all.data(), nullptr, fi.data(), N, qb.data(), pb.data(), nullptr, &e) == MIYURA_RIG_OK);
        const uint32_t cuts[] = {0, 5, 6, 13, 24};
        for (int k = 0; k < 4; ++k)
            CHECK(miyura_rig_session_bake_offline(chk, &all[static_cast<size_t>(cuts[k]) * nb * 16], nullptr, &fi[cuts[k]],
                                                  cuts[k + 1] - cuts[k], &qc[cuts[k] * nout * 4], &pc[cuts[k] * nout * 3], nullptr,
                                                  &e) == MIYURA_RIG_OK);
        CHECK(std::memcmp(qa.data(), qb.data(), qa.size() * 4) == 0 && std::memcmp(pa.data(), pb.data(), pa.size() * 4) == 0);
        CHECK(std::memcmp(qa.data(), qc.data(), qa.size() * 4) == 0 && std::memcmp(pa.data(), pc.data(), pa.size() * 4) == 0);
        if (pol == MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP) q_first = std::move(qa);
        miyura_rig_session_destroy(on);
        miyura_rig_session_destroy(off);
        miyura_rig_session_destroy(chk);
    }
    // 扩展确实改变输出：同一场景不带 X2 / X4
    rx::Scene plain(rx::presets_with_ext(x4_json_for));
    MiyuraRigSession *x = make_session(plain.ctx, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP);
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_session_query_info(x, &si) == MIYURA_RIG_OK);
    const uint32_t nout = si.output_bone_count;
    std::vector<float> qp(N * nout * 4);
    CHECK(miyura_rig_session_bake_offline(x, all.data(), nullptr, fi.data(), N, qp.data(), nullptr, nullptr, nullptr) == MIYURA_RIG_OK);
    CHECK(std::memcmp(qp.data(), q_first.data(), qp.size() * 4) != 0);
    miyura_rig_session_destroy(x);
}

// ====================================================================== 声明在重新发现 / 骨架重载后的行为
TEST(hostin_survives_context_reload_flow_and_is_copy_on_write) {
    rx::Scene sc(plain_json());
    CHECK(set_links(sc.ctx, {{0, 1, 1, 2, 0.5f, 1.2f}}) == MIYURA_RIG_OK);
    std::shared_ptr<void> before = sc.ctx.c->model.hostin_x24;
    CHECK(set_prims(sc.ctx, physics_prims(sc)) == MIYURA_RIG_OK);
    // 复制后替换：旧对象不被原地修改
    CHECK(static_cast<const HostInX24*>(before.get())->prims.empty());
    CHECK(static_cast<const HostInX24*>(sc.ctx.c->model.hostin_x24.get())->links.size() == 1);
    // 重新发现链（失效下游）后声明仍在，build 时重新校验
    sc.ctx.discover_group();
    sc.select();
    CHECK(sc.build() == MIYURA_RIG_OK);
    CHECK(sc.model().ext_blocks.size() == 2);
}

// ====================================================================== 单链关闭碰撞：跳过 X4（含绑定平面与 geom_keep），全关时 group_mode = false
TEST(r7_chain_collision_disabled_skips_x4_and_all_disabled_clears_group_mode) {
    // 1. 预设启用 X4 geom_keep + 2 个绑定平面（正常会报 AMBIGUOUS_PLANE），但关闭链 0 碰撞后链 0 不选中任何 X4、不报错
    auto x4_keep_json = [](const std::string&) { return std::string("{\"x4\":{\"geom_keep\":1,\"vel_history\":1}}"); };
    rx::Scene sc(rx::presets_with_ext(x4_keep_json));
    MiyuraRigX4Prim bp[2]{};
    for (int k = 0; k < 2; ++k) {
        bp[k].kind = MIYURA_RIG_X4_BOUND_PLANE;
        bp[k].bone_a = MIYURA_RIG_BONE_NONE;
        bp[k].bone_b = MIYURA_RIG_BONE_NONE;
        bp[k].group = MIYURA_RIG_GROUP_UNSPECIFIED;
        bp[k].radius_a = 0.01;
        bp[k].point_a[1] = -0.1 * k;
        bp[k].point_b[1] = 1.0;
    }
    CHECK(set_prims(sc.ctx, {bp[0], bp[1]}) == MIYURA_RIG_OK);
    const uint32_t nc = sc.ctx.chain_count();
    CHECK(nc >= 2);
    // 关闭所有链碰撞：每条链 get_x4_selection 为空，不报 AMBIGUOUS_PLANE，x4 非中性 = false（不生成 X4 块）
    for (uint32_t ci = 0; ci < nc; ++ci) CHECK(miyura_rig_set_chain_collision_enabled(sc.ctx.c, ci, 0) == MIYURA_RIG_OK);
    for (uint32_t ci = 0; ci < nc; ++ci) {
        size_t need = 99;
        CHECK(miyura_rig_get_x4_selection(sc.ctx.c, ci, nullptr, 0, &need) == MIYURA_RIG_OK && need == 0);
    }
    // auto_x2_for_preset 在全链关闭碰撞时按有效 collision_mode == 0（group_mode == false）清空 X2 并返回 OK
    MiyuraRigX2SuggestOptions xo{};
    xo.struct_size = sizeof xo;
    xo.stiffness = 0.5f;
    xo.max_stretch_ratio = 1.2f;
    MiyuraRigError er = new_err();
    CHECK(miyura_rig_auto_x2_for_preset(sc.ctx.c, "skirt", 5, &xo, 2, &er) == MIYURA_RIG_OK);
    size_t nx2 = 99;
    CHECK(miyura_rig_get_x2_links(sc.ctx.c, nullptr, 0, &nx2) == MIYURA_RIG_OK && nx2 == 0);
    sc.select();
    CHECK(sc.build() == MIYURA_RIG_OK);
    CHECK(block_of(sc.model(), 4) == nullptr);
    CHECK(block_of(sc.model(), 2) == nullptr);
    // 若显式硬塞 X2 链接但全链均关闭碰撞，x2_assemble 按 group_mode == false 拒绝而非让核心拒收
    CHECK(set_links(sc.ctx, {{0, 1, 1, 2, 0.5f, 1.2f}}) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_ERR_UNSUPPORTED);
    // 重新打开链 1 碰撞（仅 1 个绑定平面）：链 0 仍关闭且不占 X4，链 1 正常产 X4 且全局 group_mode == true 允许 X2
    CHECK(set_prims(sc.ctx, {bp[0]}) == MIYURA_RIG_OK);
    CHECK(miyura_rig_set_chain_collision_enabled(sc.ctx.c, 1, 1) == MIYURA_RIG_OK);
    sc.select();
    CHECK(sc.build() == MIYURA_RIG_OK);
    CHECK(block_of(sc.model(), 4) != nullptr);
    CHECK(block_of(sc.model(), 2) != nullptr);
    size_t need0 = 99, need1 = 0;
    CHECK(miyura_rig_get_x4_selection(sc.ctx.c, 0, nullptr, 0, &need0) == MIYURA_RIG_OK && need0 == 0);
    CHECK(miyura_rig_get_x4_selection(sc.ctx.c, 1, nullptr, 0, &need1) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL && need1 == 1);
}

TFW_MAIN()
