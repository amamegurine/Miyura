// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// （rig ABI 1.3）：角色资产 .miyura 的导出 / 读入（第 12 节）。全部为合成数据：
//   1. 往返逐位：合成场景（X1 + 手填碰撞体）、X4 v2（keep + 世界平面，(i)）、PMX 刚体（X2 横向连携）、
//      FBX 网格拟合（头部拟合胶囊）四条路径：直接烘焙 == 导出 -> 新上下文读入 -> 烘焙；十进制与 hex_f32 两种编码；
//   2. 再导出幂等（资产模式导出 == 原导出）；编辑状态恢复（规则 / 预设原文）；资产信息；
//   3. 资产模式契约：update_params -> WRONG_STATE；任一流水线调用退出资产模式，重新分析后与原模型逐位一致；
//   4. 绑定反例：缺绑定 420、骨名缺失 421、重名 422、拓扑不符 423、静止偏差 424（及 ALLOW 放行与警告计数）；
//      格式错误、状态错误、参数错误；失败原子（上下文不变）；两段式缓冲。
#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "rig_ext_common.h"
#include "rigmodel.h"
#include "tfw.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

// ------------------------------------------------------------------ 通用：导出、读入、烘焙
std::string export_text(MiyuraRigContext* c, uint32_t flags = 0, MiyuraRigStatus* st_out = nullptr, MiyuraRigError* err = nullptr) {
    MiyuraRigAssetExportOptions o{};
    o.struct_size = sizeof o;
    o.flags = flags;
    MiyuraRigError e = new_err();
    size_t n = 0;
    MiyuraRigStatus st = miyura_rig_export_asset(c, &o, nullptr, 0, &n, err ? err : &e);
    if (st == MIYURA_RIG_ERR_BUFFER_TOO_SMALL) {
        std::vector<char> buf(n + 1, '\x7f');
        st = miyura_rig_export_asset(c, &o, buf.data(), buf.size(), &n, err ? err : &e);
        if (st_out) *st_out = st;
        if (st != MIYURA_RIG_OK) return std::string();
        CHECK(buf[n] == '\0');
        return std::string(buf.data(), n);
    }
    if (st_out) *st_out = st;
    return std::string();
}

MiyuraRigAssetImportOptions import_opt(uint32_t flags = 0) {
    MiyuraRigAssetImportOptions o{};
    CHECK(miyura_rig_asset_import_options_default(&o) == MIYURA_RIG_OK);
    o.flags = flags;
    return o;
}

MiyuraRigStatus load(MiyuraRigContext* c, const std::string& text, MiyuraRigError* err = nullptr, uint32_t flags = 0) {
    const MiyuraRigAssetImportOptions o = import_opt(flags);
    MiyuraRigError e = new_err();
    return miyura_rig_load_asset(c, text.data(), text.size(), &o, err ? err : &e);
}

MiyuraRigAssetInfo info_of(MiyuraRigContext* c) {
    MiyuraRigAssetInfo ai{};
    ai.struct_size = sizeof ai;
    CHECK(miyura_rig_get_asset_info(c, &ai) == MIYURA_RIG_OK);
    return ai;
}

// 读入端：新上下文，同一宿主约定与骨架（不载入规则 / 预设：资产自带）
struct Host {
    rs::Ctx ctx;
    rs::Synth syn;
    explicit Host(const rs::Synth& s) : syn(s) {
        ctx.conv_identity();
        ctx.skeleton(syn);
    }
};

struct Out {
    std::vector<float> q, p;
    uint32_t nout = 0;
};

Out bake(MiyuraRigContext* c, const rs::Synth& syn, uint32_t N, uint32_t policy) {
    Out o;
    MiyuraRigSessionConfig cfg = rx::make_cfg(policy);
    MiyuraRigSession* s = nullptr;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_create(c, &cfg, &s, &e) == MIYURA_RIG_OK && s);
    if (!s) return o;
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_session_query_info(s, &si) == MIYURA_RIG_OK);
    o.nout = si.output_bone_count;
    const size_t nb = syn.bones.size();
    std::vector<double> all(static_cast<size_t>(N) * nb * 16);
    std::vector<MiyuraRigFrameInfo> fi(N);
    for (uint32_t i = 0; i < N; ++i) {
        std::vector<double> fm;
        rx::anim_matrices(syn, i, fm);
        std::memcpy(&all[static_cast<size_t>(i) * nb * 16], fm.data(), nb * 16 * sizeof(double));
        fi[i] = rx::make_finfo(i);
        fi[i].flags |= MIYURA_RIG_FRAME_FLAG_ENABLE_WIND_TURBULENCE;  // 每链湍流参数（资产模式来自 editor 区）参与
    }
    o.q.assign(static_cast<size_t>(N) * o.nout * 4, 0.0f);
    o.p.assign(static_cast<size_t>(N) * o.nout * 3, 0.0f);
    CHECK(miyura_rig_session_bake_offline(s, all.data(), nullptr, fi.data(), N, o.q.data(), o.p.data(), nullptr, &e) == MIYURA_RIG_OK);
    miyura_rig_session_destroy(s);
    return o;
}

bool same(const Out& a, const Out& b) {
    return a.nout == b.nout && a.q.size() == b.q.size() && a.p.size() == b.p.size() && !a.q.empty() &&
           std::memcmp(a.q.data(), b.q.data(), a.q.size() * 4) == 0 && std::memcmp(a.p.data(), b.p.data(), a.p.size() * 4) == 0;
}

// 核心模型描述逐位相同（链 / 节点 / 主碰撞体 / 扩展块）
bool same_model(const BuiltModel& a, const BuiltModel& b) {
    if (a.chains.size() != b.chains.size() || a.ext_blocks.size() != b.ext_blocks.size() ||
        a.collision_bones != b.collision_bones || a.external_parent != b.external_parent || a.rest_poses != b.rest_poses ||
        a.slots.size() != b.slots.size())
        return false;
    for (size_t c = 0; c < a.chains.size(); ++c) {
        MiyuraChainDesc x = a.chains[c], y = b.chains[c];
        x.nodes = y.nodes = nullptr;
        x.primary_colliders = y.primary_colliders = y.secondary_env_colliders = x.secondary_env_colliders = nullptr;
        if (std::memcmp(&x, &y, sizeof x) != 0) return false;
        if (a.nodes[c].size() != b.nodes[c].size() || a.prim[c].size() != b.prim[c].size()) return false;
        for (size_t i = 0; i < a.nodes[c].size(); ++i) {
            MiyuraNodeDesc u = a.nodes[c][i], v = b.nodes[c][i];
            u.companions = v.companions = nullptr;
            if (std::memcmp(&u, &v, sizeof u) != 0) return false;
        }
        if (!a.prim[c].empty() && std::memcmp(a.prim[c].data(), b.prim[c].data(), a.prim[c].size() * sizeof a.prim[c][0]) != 0)
            return false;
    }
    for (size_t i = 0; i < a.ext_blocks.size(); ++i)
        if (a.ext_blocks[i].id != b.ext_blocks[i].id || a.ext_blocks[i].version != b.ext_blocks[i].version ||
            a.ext_blocks[i].bytes != b.ext_blocks[i].bytes)
            return false;
    return true;
}

// 往返：两种编码 × 两种时间策略逐位；读入端再导出与原导出相同；资产信息
void roundtrip(MiyuraRigContext* src, const rs::Synth& syn, const char* tag, uint32_t N = 48) {
    const MiyuraRigAssetInfo a0 = info_of(src);
    CHECK_EQ(a0.mode, 0u);
    std::printf("  [asset] %s: chains %zu, extensions:", tag, src->model.built->chains.size());
    for (const auto& b : src->model.built->ext_blocks) std::printf(" x%u v%u", b.id, b.version);
    std::printf("\n");
    for (uint32_t pol : {MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP}) {
        const Out direct = bake(src, syn, N, pol);
        for (uint32_t flags : {0u, static_cast<uint32_t>(MIYURA_RIG_ASSET_EXPORT_HEX_F32)}) {
            const std::string text = export_text(src, flags);
            CHECK(!text.empty());
            Host h(syn);
            MiyuraRigError e = new_err();
            const MiyuraRigStatus st = load(h.ctx.c, text, &e);
            if (st != MIYURA_RIG_OK) std::printf("  [asset] %s: load status %d code %u chain %d node %d\n", tag, st, e.code, e.chain_index, e.node_index);
            CHECK(st == MIYURA_RIG_OK);
            if (st != MIYURA_RIG_OK) continue;
            const MiyuraRigAssetInfo ai = info_of(h.ctx.c);
            const BuiltModel& sm = *src->model.built;
            CHECK_EQ(ai.mode, 1u);
            CHECK_EQ(ai.chain_count, static_cast<uint32_t>(sm.chains.size()));
            CHECK_EQ(ai.collision_bone_count, static_cast<uint32_t>(sm.collision_bones.size()));
            CHECK_EQ(ai.output_bone_count, static_cast<uint32_t>(sm.slots.size()));
            CHECK_EQ(ai.extension_count, static_cast<uint32_t>(sm.ext_blocks.size()));
            CHECK_EQ(ai.rest_warn_count, 0u);
            CHECK((ai.flags & 7u) == 7u && (ai.flags & 8u) == 0u);
            CHECK(same_model(sm, *h.ctx.c->model.built));
            const Out via = bake(h.ctx.c, h.syn, N, pol);
            if (!same(direct, via)) std::printf("  [asset] %s: policy %u flags %u not bitwise\n", tag, pol, flags);
            CHECK(same(direct, via));
            // 再导出幂等（两种编码各自）
            CHECK(export_text(h.ctx.c, flags) == text);
            // 规则 / 预设原文已恢复
            CHECK(h.ctx.c->rules_text == src->rules_text);
        }
    }
}

// ------------------------------------------------------------------ PMX 刚体场景（与 test_rig_physics_rig 同构，名字无意义）
constexpr double kPi = 3.14159265358979323846;
constexpr uint32_t kHeadGroup = 1, kHipsGroup = 2, kSkirtGroup = 3, kHairGroup = 4;
const double kI3[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

void world_of(const double rest[16], const double Lrot[3][3], const double c[3], double out[16]) {
    double L[16] = {Lrot[0][0], Lrot[0][1], Lrot[0][2], c[0], Lrot[1][0], Lrot[1][1], Lrot[1][2], c[1],
                    Lrot[2][0], Lrot[2][1], Lrot[2][2], c[2], 0, 0, 0, 1};
    for (int r = 0; r < 4; ++r)
        for (int k = 0; k < 4; ++k) {
            double s = 0;
            for (int j = 0; j < 4; ++j) s += rest[4 * r + j] * L[4 * j + k];
            out[4 * r + k] = s;
        }
}

MiyuraRigPhysicsBody make_body(uint32_t bone, uint32_t kind, uint32_t shape, uint32_t group, uint32_t mask, double s0, double s1,
                               const double* rest = nullptr, const double Lrot[3][3] = kI3, const double c[3] = nullptr) {
    MiyuraRigPhysicsBody b;
    std::memset(&b, 0, sizeof b);
    b.bone = bone;
    b.kind = kind;
    b.shape = shape;
    b.group = group;
    b.ignore_mask = mask;
    b.size[0] = s0;
    b.size[1] = s1;
    const double z3[3] = {0, 0, 0};
    if (rest) world_of(rest, Lrot, c ? c : z3, b.world_matrix);
    else b.world_matrix[0] = b.world_matrix[5] = b.world_matrix[10] = b.world_matrix[15] = 1.0;
    return b;
}

struct PmxScene {
    rs::Ctx ctx;
    rs::Synth syn;
    int root = 0, hips = 0, head = 0;
    int hair[3][3] = {}, skirt[4][3] = {};
    std::vector<MiyuraRigPhysicsBody> bodies;
    std::vector<MiyuraRigPhysicsJoint> joints;

    PmxScene() {
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
        root = syn.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        hips = syn.add("hips", root, 0, 0.875, 0, 0, 1.0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        head = syn.add("head", root, 0, 1.5, 0, 0, 1.7, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        for (int s = 0; s < 3; ++s) {
            const double a = 2.0 * kPi * s / 3.0, hx = 0.06 * std::cos(a), hz = 0.06 * std::sin(a);
            int p = head;
            for (int k = 0; k < 3; ++k) {
                const std::string nm = "Bone." + std::to_string(s * 3 + k);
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
        const double ch[3] = {0.125, 0, 0};
        bodies.push_back(make_body(static_cast<uint32_t>(head), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, kHeadGroup, 0, 0.125, 0,
                                   &M[static_cast<size_t>(head) * 16], kI3, ch));
        const double cc[3] = {-0.0625, 0, 0};
        const double Rc[3][3] = {{0, 1, 0}, {1, 0, 0}, {0, 0, -1}};
        bodies.push_back(make_body(static_cast<uint32_t>(hips), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_CAPSULE, kHipsGroup, 0, 0.125,
                                   0.125, &M[static_cast<size_t>(hips) * 16], Rc, cc));
        uint32_t hb[3][3], sb[4][3];
        for (int s = 0; s < 3; ++s)
            for (int k = 0; k < 3; ++k) {
                hb[s][k] = static_cast<uint32_t>(bodies.size());
                bodies.push_back(make_body(static_cast<uint32_t>(hair[s][k]), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_CAPSULE, kHairGroup,
                                           1u << kHeadGroup, 0.015 + 0.001 * k, 0.05));
            }
        for (int i = 0; i < 4; ++i)
            for (int k = 0; k < 3; ++k) {
                sb[i][k] = static_cast<uint32_t>(bodies.size());
                bodies.push_back(make_body(static_cast<uint32_t>(skirt[i][k]), k == 2 ? MIYURA_RIG_PBODY_DYNAMIC_ALIGNED : MIYURA_RIG_PBODY_DYNAMIC,
                                           MIYURA_RIG_SHAPE_SPHERE, kSkirtGroup, 1u << kHeadGroup, 0.025, 0));
            }
        for (int s = 0; s < 3; ++s) {
            joints.push_back({0u, hb[s][0]});
            for (int k = 0; k < 2; ++k) joints.push_back({hb[s][k], hb[s][k + 1]});
        }
        for (int i = 0; i < 4; ++i) {
            joints.push_back({1u, sb[i][0]});
            for (int k = 0; k < 2; ++k) joints.push_back({sb[i][k], sb[i][k + 1]});
            for (int k = 0; k < 3; ++k) joints.push_back({sb[i][k], sb[(i + 1) % 4][k]});
        }
        ctx.skeleton(syn);
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_physics_rig(ctx.c, bodies.data(), static_cast<uint32_t>(bodies.size()), joints.data(),
                                         static_cast<uint32_t>(joints.size()), 0, &e) == MIYURA_RIG_OK);
        ctx.discover_group();
        MiyuraRigX2SuggestOptions xo{};
        xo.struct_size = sizeof xo;
        xo.stiffness = 0.5f;
        xo.max_stretch_ratio = 1.2f;
        CHECK(miyura_rig_physics_rig_auto_x2(ctx.c, &xo, 4, &e) == MIYURA_RIG_OK);
        MiyuraRigSelectOptions so{};
        so.struct_size = sizeof so;
        CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_run_preflight(ctx.c, 0, &e) == MIYURA_RIG_OK);
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
        CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    }
};

// ------------------------------------------------------------------ FBX 网格拟合场景：头下 4 条头发、头部球状网格
struct FbxScene {
    rs::Ctx ctx;
    rs::Synth syn;
    int head = 0;
    FbxScene() {
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
        const int hips = syn.add("hips", -1, 0.0, 0.9, 0.0, 0.0, 1.1, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int spine = syn.add("spine", hips, 0.0, 1.1, 0.0, 0.0, 1.4, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        head = syn.add("head", spine, 0.0, 1.4, 0.0, 0.0, 1.65, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        std::vector<uint32_t> roots;
        for (int c = 0; c < 4; ++c) {
            const double a = kPi * 0.5 * static_cast<double>(c);
            const double dn[3] = {0.0, -1.0, 0.0};
            double h[3] = {0.13 * std::cos(a), 1.58, 0.13 * std::sin(a)};
            int p = head;
            for (int k = 0; k < 3; ++k) {
                const std::string nm = "hair_" + std::to_string(c) + "_" + std::to_string(k + 1);
                p = syn.add_dir(nm.c_str(), p, h, dn, 0.08);
                if (k == 0) roots.push_back(static_cast<uint32_t>(p));
                h[1] -= 0.08;
            }
        }
        ctx.skeleton(syn);
        ctx.candidates(roots);
        ctx.discover_group();
        // 头部球状网格（斐波那契球面）+ 躯干圆柱
        std::vector<double> pos;
        std::vector<uint32_t> bone;
        const double ga = kPi * (3.0 - std::sqrt(5.0));
        for (int i = 0; i < 500; ++i) {
            const double y = 1.0 - 2.0 * (static_cast<double>(i) + 0.5) / 500.0, rr = std::sqrt(1.0 - y * y), a = ga * i;
            pos.insert(pos.end(), {0.10 * rr * std::cos(a), 1.52 + 0.10 * y, 0.10 * rr * std::sin(a)});
            bone.push_back(static_cast<uint32_t>(head));
        }
        for (int k = 0; k < 12; ++k)
            for (int j = 0; j < 16; ++j) {
                const double a = 2.0 * kPi * j / 16.0;
                pos.insert(pos.end(), {0.10 * std::cos(a), 1.08 + 0.34 * k / 11.0, 0.10 * std::sin(a)});
                bone.push_back(static_cast<uint32_t>(spine));
            }
        MiyuraRigMeshFitInput in{};
        in.struct_size = sizeof in;
        in.vertex_count = static_cast<uint32_t>(bone.size());
        in.positions = pos.data();
        in.primary_bone = bone.data();
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_fit_mesh_colliders(ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
        MiyuraRigSelectOptions so{};
        so.struct_size = sizeof so;
        CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_run_preflight(ctx.c, 0, &e) == MIYURA_RIG_OK);
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
        CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    }
};

// X4：hips 上的内球 + 世界平面（bone NONE，(i) 冻结进资产）
MiyuraRigX4Prim x4_plane(double y) {
    MiyuraRigX4Prim p{};
    p.kind = MIYURA_RIG_X4_BOUND_PLANE;
    p.bone_a = MIYURA_RIG_BONE_NONE;
    p.bone_b = MIYURA_RIG_BONE_NONE;
    p.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    p.point_a[1] = y;
    p.point_b[1] = 1.0;
    return p;
}
MiyuraRigX4Prim x4_sphere(uint32_t bone, double r) {
    MiyuraRigX4Prim p{};
    p.kind = MIYURA_RIG_X4_INNER_SPHERE;
    p.bone_a = bone;
    p.bone_b = MIYURA_RIG_BONE_NONE;
    p.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    p.radius_a = r;
    return p;
}

std::string x1_json_for(const std::string& name) {
    if (name == "skirt") return "{\"x1\":" + rx::x1_obj("{\"keys\":[[0,1],[1,3]]}", "0.8", "{\"keys\":[[0,1],[1,0.2]]}") + "}";
    if (name == "ponytail") return "{\"x1\":" + rx::x1_obj("", "", "0.3") + "}";
    return std::string();
}

// 合成场景的导出原文（反例共用）
std::string synth_asset(rx::Scene& sc) {
    const std::string t = export_text(sc.ctx.c);
    CHECK(!t.empty());
    return t;
}

int bone_index(const rs::Synth& s, const char* name) {
    for (size_t i = 0; i < s.bones.size(); ++i)
        if (s.bones[i].name == name) return static_cast<int>(i);
    return -1;
}

// 当前 rig ABI 写进新导出资产的 rig_abi 记录；改成旧次版本即模拟既有旧资产（1.5 起旧 1.3 / 1.4 资产须再导出逐字节不变）
std::string rig_abi_key(uint32_t minor = MIYURA_RIG_ABI_MINOR) {
    return "\"rig_abi\":{\"major\":1,\"minor\":" + std::to_string(minor) + "}";
}

std::string replace_once(std::string s, const std::string& from, const std::string& to) {
    const size_t at = s.find(from);
    CHECK(at != std::string::npos);
    if (at != std::string::npos) s.replace(at, from.size(), to);
    return s;
}

}  // namespace

// ------------------------------------------------------------------ 1. 往返逐位
TEST(synth_x1_colliders_roundtrip_bitwise) {
    rx::Scene sc(rx::presets_with_ext(x1_json_for));
    roundtrip(sc.ctx.c, sc.syn, "synth_x1");
}

TEST(pmx_physics_rig_roundtrip_bitwise) {
    PmxScene sc;
    roundtrip(sc.ctx.c, sc.syn, "pmx");
    // 对照：editor 区里的湍流种子确实被读入并参与烘焙（改种子 -> 输出不同），说明上面的逐位相同不是空比较
    const std::string text = export_text(sc.ctx.c);
    const size_t at = text.find("\"seed\":\"");
    CHECK(at != std::string::npos);
    if (at != std::string::npos) {
        std::string t2 = text;
        char& ch = t2[at + 8 + 15];
        ch = ch == '0' ? '1' : '0';
        Host h(sc.syn), h2(sc.syn);
        CHECK(load(h.ctx.c, text) == MIYURA_RIG_OK && load(h2.ctx.c, t2) == MIYURA_RIG_OK);
        const Out a = bake(h.ctx.c, h.syn, 48, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
        const Out b = bake(h2.ctx.c, h2.syn, 48, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
        CHECK(a.q.size() == b.q.size() && !same(a, b));
    }
}

TEST(x4_keep_world_plane_and_x9_roundtrip_bitwise) {
    // X4 v2（keep）+ 世界平面；X9 自动启用（预设显式 x9 使 Scene 不关闭它）
    rx::Scene sc(rx::presets_with_ext([](const std::string& n) {
        if (n == "ponytail")
            return std::string("{\"x4\":{\"geom_keep\":1,\"vel_history\":1},\"x9\":{\"group_mask\":65536,\"collide_mask\":131072,\"radius_scale\":2}}");
        return std::string();
    }));
    std::vector<MiyuraRigX4Prim> v = {x4_sphere(static_cast<uint32_t>(sc.hips), 0.05), x4_plane(1.3)};
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_x4_prims(sc.ctx.c, v.data(), static_cast<uint32_t>(v.size()), &e) == MIYURA_RIG_OK);
    CHECK(sc.build() == MIYURA_RIG_OK);
    bool has_x4_v2 = false, has_x9 = false;
    for (const auto& b : sc.model().ext_blocks) {
        if (b.id == 4 && b.version == 2u) has_x4_v2 = true;
        if (b.id == 9) has_x9 = true;
    }
    CHECK(has_x4_v2 && has_x9);
    roundtrip(sc.ctx.c, sc.syn, "x4_keep");
    // scene_x4 标记了世界记录
    const std::string t = export_text(sc.ctx.c);
    CHECK(t.find("\"scene_x4\":[]") == std::string::npos);
}

TEST(fbx_mesh_fit_roundtrip_bitwise) {
    FbxScene sc;
    roundtrip(sc.ctx.c, sc.syn, "fbx");
}

// 骨架对象缩放：宿主骨架以厘米给出、对象缩放 0.01（权威米相同）-> 绑定无偏差；缺少对象缩放 -> 424
TEST(armature_scale_binding_uses_authoritative_meters) {
    rx::Scene sc(rx::presets_with_ext(x1_json_for));
    const std::string text = synth_asset(sc);
    rs::Synth cm = sc.syn;
    for (rs::SynBone& b : cm.bones)
        for (int k = 0; k < 3; ++k) {
            b.head[k] *= 100.0;
            b.tail[k] *= 100.0;
        }
    {
        rs::Ctx c;
        c.conv_identity();
        const double A[16] = {0.01, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 1};
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_armature_world(c.c, A, MIYURA_RIG_ARMATURE_WORLD_NO_WORLD_UP, &e) == MIYURA_RIG_OK);
        c.skeleton(cm);
        e = new_err();
        const MiyuraRigStatus st = load(c.c, text, &e);
        if (st != MIYURA_RIG_OK) std::printf("  [asset] armscale: status %d code %u\n", st, e.code);
        CHECK(st == MIYURA_RIG_OK);
        const MiyuraRigAssetInfo ai = info_of(c.c);
        CHECK(ai.mode == 1u && ai.rest_warn_count == 0u && ai.rest_max_dev_m < 1e-6f);
    }
    {
        rs::Ctx c;
        c.conv_identity();
        c.skeleton(cm);
        MiyuraRigError e = new_err();
        CHECK(load(c.c, text, &e) != MIYURA_RIG_OK);
        CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_ASSET_REST_MISMATCH));
    }
}

// ------------------------------------------------------------------ 2. 编辑状态与 NO_SOURCES
TEST(no_sources_export_still_binds_and_bakes) {
    rx::Scene sc(rx::presets_with_ext(x1_json_for));
    const std::string full = export_text(sc.ctx.c), lean = export_text(sc.ctx.c, MIYURA_RIG_ASSET_EXPORT_NO_SOURCES);
    CHECK(!lean.empty() && lean.size() < full.size());
    CHECK(lean.find("\"sources\"") == std::string::npos);
    Host h(sc.syn);
    CHECK(load(h.ctx.c, lean) == MIYURA_RIG_OK);
    CHECK_EQ(info_of(h.ctx.c).flags & 2u, 0u);
    CHECK(same(bake(sc.ctx.c, sc.syn, 24, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY), bake(h.ctx.c, h.syn, 24, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY)));
}

// ------------------------------------------------------------------ 3. 资产模式契约
TEST(asset_mode_blocks_hot_update_and_pipeline_exits) {
    rx::Scene sc(rx::presets_with_ext(x1_json_for));
    const std::string text = synth_asset(sc);
    Host h(sc.syn);
    CHECK(load(h.ctx.c, text) == MIYURA_RIG_OK);
    MiyuraRigSessionConfig cfg = rx::make_cfg(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraRigSession* s = nullptr;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_create(h.ctx.c, &cfg, &s, &e) == MIYURA_RIG_OK && s);
    e = new_err();
    CHECK(miyura_rig_session_update_params(s, h.ctx.c, &e) != MIYURA_RIG_OK);
    CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_WRONG_STATE));
    miyura_rig_session_destroy(s);
    // 恢复的规则 / 预设足以重新分析：任一流水线调用退出资产模式；重新分析得到与原模型相同的核心描述
    h.ctx.accept_suggestions();
    CHECK_EQ(info_of(h.ctx.c).mode, 0u);
    {
        const float zero = 0.0f;
        MiyuraRigError xe = new_err();
        CHECK(miyura_rig_set_extension_param(h.ctx.c, 9, "repulsion_stiffness", 19, &zero, 1, &xe) == MIYURA_RIG_OK);
    }
    h.ctx.discover_group();
    MiyuraRigColliderPrim col[2]{};
    col[0].shape = MIYURA_RIG_SHAPE_SPHERE;
    col[0].bone_a = static_cast<uint32_t>(sc.head);
    col[0].bone_b = MIYURA_RIG_BONE_NONE;
    col[0].group = MIYURA_RIG_GROUP_UNSPECIFIED;
    col[0].radius = 0.1;
    col[0].point_a[0] = 0.1;
    col[1].shape = MIYURA_RIG_SHAPE_CAPSULE;
    col[1].bone_a = static_cast<uint32_t>(sc.hips);
    col[1].bone_b = static_cast<uint32_t>(sc.spine);
    col[1].group = MIYURA_RIG_GROUP_UNSPECIFIED;
    col[1].radius = 0.1;
    col[1].point_b[0] = 0.3;
    CHECK(miyura_rig_set_collider_prims(h.ctx.c, col, 2, &e) == MIYURA_RIG_OK);
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(h.ctx.c, &so, &e) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
    CHECK(miyura_rig_build_model(h.ctx.c, &bo, &e) == MIYURA_RIG_OK);
    CHECK(!h.ctx.c->model.built->from_asset);
    CHECK(same_model(sc.model(), *h.ctx.c->model.built));
    // 分析模式下热更新恢复可用
    s = nullptr;
    CHECK(miyura_rig_session_create(h.ctx.c, &cfg, &s, &e) == MIYURA_RIG_OK && s);
    CHECK(miyura_rig_session_update_params(s, h.ctx.c, &e) == MIYURA_RIG_OK);
    miyura_rig_session_destroy(s);
}

// ------------------------------------------------------------------ 4. 反例
TEST(binding_errors) {
    rx::Scene sc(rx::presets_with_ext(x1_json_for));
    const std::string text = synth_asset(sc);
    // 420：没有 miyura_rig 命名空间
    {
        Host h(sc.syn);
        MiyuraRigError e = new_err();
        CHECK(load(h.ctx.c, replace_once(text, "\"miyura_rig\":", "\"other_tool\":"), &e) != MIYURA_RIG_OK);
        CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_ASSET_NO_BINDING));
    }
    // 421：宿主里没有该骨名
    {
        rs::Synth s = sc.syn;
        s.bones[static_cast<size_t>(bone_index(s, "skirt_2_2"))].name = "renamed";
        Host h(s);
        MiyuraRigError e = new_err();
        CHECK(load(h.ctx.c, text, &e) != MIYURA_RIG_OK);
        CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_ASSET_BONE_NOT_FOUND));
        CHECK_EQ(info_of(h.ctx.c).mode, 0u);
    }
    // 422：重名
    {
        rs::Synth s = sc.syn;
        s.bones[static_cast<size_t>(bone_index(s, "ref"))].name = "skirt_1_1";  // 非引用骨改成与链骨同名
        Host h(s);
        MiyuraRigError e = new_err();
        CHECK(load(h.ctx.c, text, &e) != MIYURA_RIG_OK);
        CHECK(e.code == MIYURA_RIG_CODE_ASSET_BONE_AMBIGUOUS);
    }
    // 423：主干骨名字互换 -> 不成父子链
    {
        rs::Synth s = sc.syn;
        const size_t a = static_cast<size_t>(bone_index(s, "skirt_0_1")), b = static_cast<size_t>(bone_index(s, "skirt_0_2"));
        std::swap(s.bones[a].name, s.bones[b].name);
        Host h(s);
        MiyuraRigError e = new_err();
        CHECK(load(h.ctx.c, text, &e) != MIYURA_RIG_OK);
        CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_ASSET_TOPOLOGY_MISMATCH));
    }
    // 424：静止几何偏差 >= 1 mm；ALLOW 放行并计数；1e-4 m 只警告
    {
        rs::Synth s = sc.syn;
        rs::SynBone& b = s.bones[static_cast<size_t>(bone_index(s, "ponytail_3"))];
        b.head[0] += 0.004;
        b.tail[0] += 0.004;
        Host h(s);
        MiyuraRigError e = new_err();
        CHECK(load(h.ctx.c, text, &e) != MIYURA_RIG_OK);
        CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_ASSET_REST_MISMATCH));
        CHECK(e.chain_index >= 0 && e.node_index >= 1);
        Host h2(s);
        CHECK(load(h2.ctx.c, text, nullptr, MIYURA_RIG_ASSET_IMPORT_ALLOW_REST_MISMATCH) == MIYURA_RIG_OK);
        const MiyuraRigAssetInfo ai = info_of(h2.ctx.c);
        CHECK(ai.mode == 1u && ai.rest_warn_count > 0u && ai.rest_max_dev_m > 1e-3f);
    }
    {
        rs::Synth s = sc.syn;
        rs::SynBone& b = s.bones[static_cast<size_t>(bone_index(s, "ponytail_3"))];
        b.head[0] += 1e-4;
        b.tail[0] += 1e-4;
        Host h(s);
        CHECK(load(h.ctx.c, text) == MIYURA_RIG_OK);
        const MiyuraRigAssetInfo ai = info_of(h.ctx.c);
        CHECK(ai.rest_warn_count > 0u && ai.rest_max_dev_m < 1e-3f && ai.rest_max_dev_m > 1e-5f);
    }
}

TEST(format_state_argument_errors_and_atomicity) {
    rx::Scene sc(rx::presets_with_ext(x1_json_for));
    const std::string text = synth_asset(sc);
    MiyuraRigError e = new_err();
    // 读入前置：宿主约定与骨架
    {
        rs::Ctx bare;
        e = new_err();
        CHECK(load(bare.c, text, &e) != MIYURA_RIG_OK);
        CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_WRONG_STATE));
        // 未构建时导出
        MiyuraRigStatus st = MIYURA_RIG_OK;
        e = new_err();
        CHECK(export_text(bare.c, 0, &st, &e).empty());
        CHECK(st != MIYURA_RIG_OK);
        CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_WRONG_STATE));
        CHECK_EQ(info_of(bare.c).mode, 0u);
    }
    // 格式错误 -> SCHEMA；失败原子：分析模式的已构建模型不变
    {
        const BuiltModel* before = sc.ctx.c->model.built.get();
        e = new_err();
        CHECK(load(sc.ctx.c, text.substr(0, text.size() / 2), &e) == MIYURA_RIG_ERR_JSON_SYNTAX);
        e = new_err();
        CHECK(load(sc.ctx.c, "{\"zz_unknown\":1," + text.substr(1), &e) == MIYURA_RIG_ERR_SCHEMA);
        CHECK(sc.ctx.c->model.built_valid && sc.ctx.c->model.built.get() == before);
        e = new_err();
        CHECK(load(sc.ctx.c, std::string(), &e) == MIYURA_RIG_ERR_JSON_SYNTAX);
        // 绑定失败同样原子
        e = new_err();
        CHECK(load(sc.ctx.c, replace_once(text, "\"miyura_rig\":", "\"other_tool\":"), &e) != MIYURA_RIG_OK);
        CHECK(sc.ctx.c->model.built_valid && sc.ctx.c->model.built.get() == before);
        CHECK(export_text(sc.ctx.c) == text);
    }
    // 参数错误
    {
        MiyuraRigAssetExportOptions o{};
        o.struct_size = sizeof o;
        o.flags = 4u;
        size_t n = 0;
        e = new_err();
        CHECK(miyura_rig_export_asset(sc.ctx.c, &o, nullptr, 0, &n, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_BAD_FLAGS));
        o.flags = 0;
        o.struct_size = 4;
        CHECK(miyura_rig_export_asset(sc.ctx.c, &o, nullptr, 0, &n, &e) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
        CHECK(miyura_rig_export_asset(nullptr, nullptr, nullptr, 0, &n, &e) == MIYURA_RIG_ERR_NULL_POINTER);
        // 缓冲恰为长度（无 NUL 位置）-> BUFFER_TOO_SMALL；长度 + 1 成功
        n = 0;
        CHECK(miyura_rig_export_asset(sc.ctx.c, nullptr, nullptr, 0, &n, &e) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
        CHECK_EQ(n, text.size());
        std::vector<char> buf(n);
        CHECK(miyura_rig_export_asset(sc.ctx.c, nullptr, buf.data(), buf.size(), &n, &e) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
        buf.resize(n + 1);
        CHECK(miyura_rig_export_asset(sc.ctx.c, nullptr, buf.data(), buf.size(), &n, &e) == MIYURA_RIG_OK);
        CHECK(std::string(buf.data(), n) == text);

        MiyuraRigAssetImportOptions io = import_opt();
        io.flags = 2u;
        e = new_err();
        CHECK(miyura_rig_load_asset(sc.ctx.c, text.data(), text.size(), &io, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_BAD_FLAGS));
        io = import_opt();
        io.rest_fail_m = io.rest_warn_m * 0.5f;
        CHECK(miyura_rig_load_asset(sc.ctx.c, text.data(), text.size(), &io, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        io = import_opt();
        io.struct_size = 8;
        CHECK(miyura_rig_load_asset(sc.ctx.c, text.data(), text.size(), &io, &e) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
        CHECK(miyura_rig_load_asset(nullptr, text.data(), text.size(), nullptr, &e) == MIYURA_RIG_ERR_NULL_POINTER);
        MiyuraRigAssetInfo ai{};
        ai.struct_size = 8;
        CHECK(miyura_rig_get_asset_info(sc.ctx.c, &ai) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
        CHECK(sc.ctx.c->model.built_valid && !sc.ctx.c->model.built->from_asset);
    }
}

// 同一物理骨在不同链上具有不同按链局部 radius_override 时，.miyura 导出 / 读入 / 烘焙逐位一致
TEST(r1_per_chain_radius_override_roundtrip_bitwise) {
    rs::Ctx ctx;
    rs::Synth syn;
    ctx.conv_identity();
    ctx.load_rules_file();
    ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    const int head = syn.add("head", -1, 0.0, 1.4, 0.0, 0.0, 1.65, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const double dn[3] = {0.0, -1.0, 0.0};
    auto add_hair = [&](const char* tag, double x0) {
        double h[3] = {x0, 1.62, 0.0};
        int p = head, root = -1;
        for (int k = 0; k < 3; ++k) {
            p = syn.add_dir((std::string(tag) + "_" + std::to_string(k)).c_str(), p, h, dn, 0.08);
            if (k == 0) root = p;
            h[1] -= 0.08;
        }
        return static_cast<uint32_t>(root);
    };
    const uint32_t r_tight = add_hair("hair_tight", 0.11);
    const uint32_t r_far = add_hair("hair_far", 0.25);
    ctx.skeleton(syn);
    ctx.candidates({r_tight, r_far});
    ctx.discover_group();
    // 头部球状网格半径 0.13 m：链 0 触发局部缩容，链 1 保持完整 0.13 m
    std::vector<double> pos;
    std::vector<uint32_t> bone;
    const double ga = kPi * (3.0 - std::sqrt(5.0));
    for (int i = 0; i < 400; ++i) {
        const double y = 1.0 - 2.0 * (static_cast<double>(i) + 0.5) / 400.0, rr = std::sqrt(1.0 - y * y), a = ga * i;
        pos.insert(pos.end(), {0.13 * rr * std::cos(a), 1.52 + 0.13 * y, 0.13 * rr * std::sin(a)});
        bone.push_back(static_cast<uint32_t>(head));
    }
    MiyuraRigMeshFitInput in{};
    in.struct_size = sizeof in;
    in.vertex_count = static_cast<uint32_t>(bone.size());
    in.positions = pos.data();
    in.primary_bone = bone.data();
    MiyuraRigMeshFitOptions mo{};
    CHECK(miyura_rig_mesh_fit_options_default(&mo) == MIYURA_RIG_OK);
    mo.radius_quantile = 1.0f;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_fit_mesh_colliders(ctx.c, &in, &mo, &e) == MIYURA_RIG_OK);
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_run_preflight(ctx.c, 0, &e) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
    CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    const MiyuraModelDesc* md = nullptr;
    CHECK(miyura_rig_get_model(ctx.c, &md) == MIYURA_RIG_OK && md && md->chain_count == 2);
    CHECK(md->chains[0].primary_colliders[0].radius < md->chains[1].primary_colliders[0].radius - 0.005f);
    roundtrip(ctx.c, syn, "r1_per_chain_radius");
}

// ------------------------------------------------------------------ 7. collision_enabled: false 往返 + 旧 1.3 资产再导出逐字节不变
TEST(r7_collision_disabled_roundtrip_and_v13_reexport_byte_identical) {
    // (a) 链 0 关闭碰撞 -> 导出 .miyura -> 读入 -> 再导出逐字节一致 + 退出资产模式重分析后保留关闭覆盖
    rx::Scene sc(rx::presets_with_ext(x1_json_for));
    CHECK(miyura_rig_set_chain_collision_enabled(sc.ctx.c, 0, 0) == MIYURA_RIG_OK);
    sc.select();
    CHECK(sc.build() == MIYURA_RIG_OK);
    const std::string text1 = export_text(sc.ctx.c, 0);
    CHECK(text1.find("\"collision_enabled\":false") != std::string::npos);
    Host h(sc.syn);
    CHECK(load(h.ctx.c, text1) == MIYURA_RIG_OK);
    const std::string text2 = export_text(h.ctx.c, 0);
    CHECK(text1 == text2);
    // 退出资产模式并重新发现链：overrides.chains 中的 collision_enabled: false 已恢复至 ov.collision_disabled
    h.ctx.accept_suggestions();
    h.ctx.discover_group();
    CHECK((h.ctx.info(0).flags & MIYURA_RIG_CHAIN_FLAG_COLLISION_DISABLED) != 0u);
    CHECK((h.ctx.info(1).flags & MIYURA_RIG_CHAIN_FLAG_COLLISION_DISABLED) == 0u);

    // (b) 模拟既有 1.3 .miyura 资产（rig_abi.minor == 3，无 collision_enabled 键）：读入后再导出必须逐字节一致
    rx::Scene sc13(rx::presets_with_ext(x1_json_for));
    const std::string text_v14 = synth_asset(sc13);
    CHECK(text_v14.find("\"collision_enabled\"") == std::string::npos);  // 默认 true 时省略
    for (uint32_t old_minor : {3u, 4u}) {  // 既有 1.3 与 1.4 资产
        const std::string text_v13 = replace_once(text_v14, rig_abi_key(), rig_abi_key(old_minor));
        CHECK(text_v13 != text_v14);
        Host h13(sc13.syn);
        CHECK(load(h13.ctx.c, text_v13) == MIYURA_RIG_OK);
        const std::string reexport_v13 = export_text(h13.ctx.c, 0);
        CHECK(reexport_v13 == text_v13);
    }
}

// ------------------------------------------------------------------ 8. 非默认 mesh_fit 裕量 .miyura 往返与默认严格省略
TEST(r12_mesh_fit_margin_asset_roundtrip_and_default_omission) {
    auto build_mf_scene = [](float margin, rs::Ctx& ctx, rs::Synth& syn) {
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
        const int head = syn.add("head", -1, 0.0, 1.4, 0.0, 0.0, 1.65, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const double dn[3] = {0.0, -1.0, 0.0};
        double h[3] = {0.26, 1.62, 0.0};
        int p = head, root = -1;
        for (int k = 0; k < 3; ++k) {
            p = syn.add_dir(("hair_side_" + std::to_string(k)).c_str(), p, h, dn, 0.08);
            if (k == 0) root = p;
            h[1] -= 0.08;
        }
        ctx.skeleton(syn);
        ctx.candidates({static_cast<uint32_t>(root)});
        ctx.discover_group();
        std::vector<double> pos;
        std::vector<uint32_t> bone;
        const double ga = kPi * (3.0 - std::sqrt(5.0));
        for (int i = 0; i < 400; ++i) {
            const double y = 1.0 - 2.0 * (static_cast<double>(i) + 0.5) / 400.0, rr = std::sqrt(1.0 - y * y), a = ga * i;
            pos.insert(pos.end(), {0.10 * rr * std::cos(a), 1.52 + 0.10 * y, 0.10 * rr * std::sin(a)});
            bone.push_back(static_cast<uint32_t>(head));
        }
        MiyuraRigMeshFitInput in{};
        in.struct_size = sizeof in;
        in.vertex_count = static_cast<uint32_t>(bone.size());
        in.positions = pos.data();
        in.primary_bone = bone.data();
        MiyuraRigError e = new_err();
        if (margin == 0.0f) {
            CHECK(miyura_rig_fit_mesh_colliders(ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
        } else {
            MiyuraRigMeshFitOptions mo{};
            CHECK(miyura_rig_mesh_fit_options_default(&mo) == MIYURA_RIG_OK);
            mo.radius_margin = margin;
            CHECK(miyura_rig_fit_mesh_colliders(ctx.c, &in, &mo, &e) == MIYURA_RIG_OK);
        }
        MiyuraRigSelectOptions so{};
        so.struct_size = sizeof so;
        CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_run_preflight(ctx.c, 0, &e) == MIYURA_RIG_OK);
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
        CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    };

    // (a) 默认 0.0f / 0.75f：editor.miyura_rig 严格省略 "mesh_fit" 键，往返逐字节一致
    rs::Ctx c0;
    rs::Synth s0;
    build_mf_scene(0.0f, c0, s0);
    const std::string t0 = export_text(c0.c, 0);
    CHECK(t0.find("\"mesh_fit\"") == std::string::npos);
    const MiyuraModelDesc* md0 = nullptr;
    CHECK(miyura_rig_get_model(c0.c, &md0) == MIYURA_RIG_OK && md0 && md0->chain_count == 1 &&
          md0->chains[0].primary_collider_count == 1);
    const float r_base = md0->chains[0].primary_colliders[0].radius;
    roundtrip(c0.c, s0, "r12_default_omit");

    // (b) 非默认 radius_margin = 0.008f：写出 editor.miyura_rig.mesh_fit，model 烘焙半径 +8 mm，
    //     导出 -> 新上下文读入 -> 再导出（含十进制与 hex_f32）均逐字节一致且烘焙逐位一致
    rs::Ctx c8;
    rs::Synth s8;
    build_mf_scene(0.008f, c8, s8);
    const MiyuraModelDesc* md8 = nullptr;
    CHECK(miyura_rig_get_model(c8.c, &md8) == MIYURA_RIG_OK && md8 && md8->chain_count == 1 &&
          md8->chains[0].primary_collider_count == 1);
    CHECK(std::fabs((md8->chains[0].primary_colliders[0].radius - r_base) - 0.008f) < 1e-5f);
    const std::string t8_dec = export_text(c8.c, 0);
    const std::string t8_hex = export_text(c8.c, MIYURA_RIG_ASSET_EXPORT_HEX_F32);
    CHECK(t8_dec.find("\"mesh_fit\":{\"radius_quantile\":") != std::string::npos);
    CHECK(t8_hex.find("\"mesh_fit\":{\"radius_quantile\":") != std::string::npos);
    Host h8(s8);
    CHECK(load(h8.ctx.c, t8_dec) == MIYURA_RIG_OK);
    CHECK(export_text(h8.ctx.c, 0) == t8_dec);
    Host h8x(s8);
    CHECK(load(h8x.ctx.c, t8_hex) == MIYURA_RIG_OK);
    CHECK(export_text(h8x.ctx.c, MIYURA_RIG_ASSET_EXPORT_HEX_F32) == t8_hex);
    roundtrip(c8.c, s8, "r12_margin_8mm");

    // (c) 反例校验：非法 mesh_fit 类型或越界定义域被拒收（失败原子）
    Host hb(s8);
    MiyuraRigError e = new_err();
    CHECK(load(hb.ctx.c, replace_once(t8_dec, "\"radius_margin\":0.008", "\"radius_margin\":-0.01"), &e) != MIYURA_RIG_OK);
    CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_OUT_OF_RANGE));
    e = new_err();
    CHECK(load(hb.ctx.c, replace_once(t8_dec, "\"radius_quantile\":0.75", "\"radius_quantile\":0"), &e) != MIYURA_RIG_OK);
    CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_OUT_OF_RANGE));
    e = new_err();
    CHECK(load(hb.ctx.c, replace_once(t8_dec, "\"radius_quantile\":0.75", "\"radius_quantile\":1.5"), &e) != MIYURA_RIG_OK);
    CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_OUT_OF_RANGE));
    e = new_err();
    CHECK(load(hb.ctx.c, replace_once(t8_dec, "\"mesh_fit\":{", "\"mesh_fit\":123,\"_drop\":{"), &e) != MIYURA_RIG_OK);
    CHECK_EQ(e.code, static_cast<uint32_t>(MIYURA_RIG_CODE_TYPE_MISMATCH));
    CHECK_EQ(info_of(hb.ctx.c).mode, 0u);
}


// ------------------------------------------------------------------ 9. PMX 混合拟合资产：读入不重跑掩码沿用 / 选择
namespace {

// PMX 刚体 + 跳过静态刚体 + 网格拟合：头（组 1）/ 胯（组 2，裙锚点）/ 侧挂肢体（组 5，掩码屏蔽裙组 3）三根骨各挂静态刚体；
// 4 条裙链（组 3，屏蔽头组 1）。sel_flags 决定选择方式：BIDIRECTIONAL = 默认结果；IGNORE_MASKS = 旧版全挂的资产形态
struct HybridScene {
    rs::Ctx ctx;
    rs::Synth syn;
    int root = 0, hips = 0, head = 0, limb = 0;
    explicit HybridScene(uint32_t sel_flags) {
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
        root = syn.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        hips = syn.add("hips", root, 0, 0.875, 0, 0, 1.0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        head = syn.add("head", root, 0, 1.5, 0, 0, 1.7, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        limb = syn.add("limb", root, 0.32, 1.35, 0, 0.32, 0.95, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        int skirt[4][3] = {};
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
        bodies.push_back(make_body(static_cast<uint32_t>(head), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, kHeadGroup, 0, 0.1, 0,
                                   &M[static_cast<size_t>(head) * 16]));
        bodies.push_back(make_body(static_cast<uint32_t>(hips), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, kHipsGroup, 0, 0.1, 0,
                                   &M[static_cast<size_t>(hips) * 16]));
        bodies.push_back(make_body(static_cast<uint32_t>(limb), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, 5u, 1u << kSkirtGroup,
                                   0.03, 0, &M[static_cast<size_t>(limb) * 16]));
        for (int i = 0; i < 4; ++i)
            for (int k = 0; k < 3; ++k) {
                const uint32_t bi = static_cast<uint32_t>(bodies.size());
                bodies.push_back(make_body(static_cast<uint32_t>(skirt[i][k]), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_SPHERE, kSkirtGroup,
                                           1u << kHeadGroup, 0.025, 0));
                joints.push_back({k == 0 ? 1u : bi - 1u, bi});
            }
        ctx.skeleton(syn);
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_physics_rig(ctx.c, bodies.data(), static_cast<uint32_t>(bodies.size()), joints.data(),
                                         static_cast<uint32_t>(joints.size()), MIYURA_RIG_PHYS_FLAG_SKIP_STATIC_COLLIDERS, &e) == MIYURA_RIG_OK);
        ctx.discover_group();
        // 网格：头球、胯圆柱、肢体圆柱（只用 primary_bone）
        std::vector<double> pos;
        std::vector<uint32_t> bone;
        const double ga = kPi * (3.0 - std::sqrt(5.0));
        for (int i = 0; i < 400; ++i) {
            const double y = 1.0 - 2.0 * (static_cast<double>(i) + 0.5) / 400.0, rr = std::sqrt(1.0 - y * y), a = ga * i;
            pos.insert(pos.end(), {0.09 * rr * std::cos(a), 1.6 + 0.09 * y, 0.09 * rr * std::sin(a)});
            bone.push_back(static_cast<uint32_t>(head));
        }
        for (int k = 0; k < 10; ++k)
            for (int j = 0; j < 16; ++j) {
                const double a = 2.0 * kPi * j / 16.0;
                pos.insert(pos.end(), {0.10 * std::cos(a), 0.88 + 0.12 * k / 9.0, 0.10 * std::sin(a)});
                bone.push_back(static_cast<uint32_t>(hips));
                pos.insert(pos.end(), {0.32 + 0.03 * std::cos(a), 0.96 + 0.38 * k / 9.0, 0.03 * std::sin(a)});
                bone.push_back(static_cast<uint32_t>(limb));
            }
        MiyuraRigMeshFitInput in{};
        in.struct_size = sizeof in;
        in.vertex_count = static_cast<uint32_t>(bone.size());
        in.positions = pos.data();
        in.primary_bone = bone.data();
        CHECK(miyura_rig_fit_mesh_colliders(ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
        MiyuraRigSelectOptions so{};
        so.struct_size = sizeof so;
        so.flags = sel_flags;
        CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_run_preflight(ctx.c, 0, &e) == MIYURA_RIG_OK);
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
        CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    }
    size_t primary_total() const {
        size_t n = 0;
        for (const auto& v : ctx.c->model.built->prim) n += v.size();
        return n;
    }
};

}  // namespace

// 1.4 / 1.3 资产（含混合拟合导出、含旧版“全挂”形态）读入 -> 再导出逐字节一致、烘焙逐位一致；
// 资产模式直接用烘焙好的主碰撞体与扩展块，不经 fit_mesh_colliders / select_colliders / x9_auto 重算
TEST(q0504_pmx_hybrid_assets_roundtrip_bitwise_without_refilter) {
    HybridScene now(MIYURA_RIG_SELECT_BIDIRECTIONAL);
    // 场景确实走到沿用：拟合原语带沿用标记
    size_t inherited = 0;
    for (const Prim& p : now.ctx.c->model.prims) inherited += p.pmx_filter_inherited ? 1u : 0u;
    CHECK(inherited >= 2u);
    roundtrip(now.ctx.c, now.syn, "pmx_hybrid_q504");

    // 旧形态：所有拟合体都挂上（等价于前的默认导出）；读入端不得按掩码再剔除
    HybridScene old(MIYURA_RIG_SELECT_BIDIRECTIONAL | MIYURA_RIG_SELECT_IGNORE_MASKS);
    CHECK(old.primary_total() > now.primary_total());  // 两种形态确有差别，下面的逐位比较不是空比较
    const std::string t14 = export_text(old.ctx.c, 0);
    CHECK(!t14.empty());
    const Out direct = bake(old.ctx.c, old.syn, 48, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    {
        Host h(old.syn);
        CHECK(load(h.ctx.c, t14) == MIYURA_RIG_OK);
        CHECK(same_model(*old.ctx.c->model.built, *h.ctx.c->model.built));
        CHECK(export_text(h.ctx.c, 0) == t14);
        CHECK(same(direct, bake(h.ctx.c, h.syn, 48, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY)));
    }
    // 1.3 资产（rig_abi.minor == 3）：读入、再导出逐字节一致，烘焙与 1.4 源逐位一致
    const std::string t13 = replace_once(t14, rig_abi_key(), rig_abi_key(3));
    CHECK(t13 != t14);
    {
        Host h(old.syn);
        CHECK(load(h.ctx.c, t13) == MIYURA_RIG_OK);
        CHECK(same_model(*old.ctx.c->model.built, *h.ctx.c->model.built));
        CHECK(export_text(h.ctx.c, 0) == t13);
        CHECK(same(direct, bake(h.ctx.c, h.syn, 48, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY)));
    }
    // 同一份 1.4 文本两次读入 -> 两个上下文烘焙逐位一致
    {
        Host a(old.syn), b(old.syn);
        CHECK(load(a.ctx.c, t14) == MIYURA_RIG_OK && load(b.ctx.c, t14) == MIYURA_RIG_OK);
        CHECK(same(bake(a.ctx.c, a.syn, 48, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP),
                   bake(b.ctx.c, b.syn, 48, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP)));
    }
}

TFW_MAIN()
