// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// M8：冻结档案回归（依据规格）。全部经公开 C ABI。
// 本测试保护“参考档案 v1”的冻结行为：tests/data/golden_v1/ 下的 .bin 数据是参考档案 v1 在参考模式下
// 对若干纯合成场景（全部在本文件内由参数合成，不读任何外部模型或动作）的逐帧输出与关键帧存档快照。
// 默认模式：重新跑每个场景，把结果与数据文件逐字节比对，并核对 manifest.txt 中的字节数与 SHA-256；
//           失败时打印首个差异所在的场景、帧（记录）序号与字节偏移。
// --regenerate：重新生成这些数据文件与 manifest.txt（默认拒绝，会把关键帧写成 v1.1 格式）。
// --regenerate-v10 <输出目录> <场景名...>：受控重生成，关键帧转成 1.0 格式写出（D1，见文件末尾）。
// （ABI v1.1）：冻结数据中的关键帧是 1.0 格式快照（abi_minor = 0、flags = 0、无元信息区）。v1.1 的包头与 112 字节元信息区
// 必然异于 1.0，因此默认模式对关键帧只比对“基础区”（负载中去掉扩展区与元信息区的部分）逐字节相等；
// 逐帧输出记录区仍整体逐字节比对。另外对每个关键帧断言：冻结的 1.0 快照可由 v1.1 实例加载，加载后存档与
// 当前运行实例一致，且其后的续跑输出与运行实例逐位相同。数据文件一字节不改。
// ！！这些数据是参考档案 v1 的冻结输出。只有在“有意变更参考档案 v1 行为”时才允许使用 --regenerate，
// ！！并且必须在提交说明里写明变更原因（缺陷修复若改变冻结档案输出，应发布新档案版本
// ！！而不是改写这些数据）。无意中比对失败说明核心行为被改动，应修核心而不是重新生成。
// 数据格式（本测试自定，已把规范布局延后到 Phase 2；全部整数小端）：
//   magic "SYGOLD1\0"(8) | u32 版本=1 | u32 记录数 | u32 每记录字节数 | u32 节点总数 | u32 终端总数 | u32 关键帧数
//   关键帧表：每项 u32 “此前已记录的记录数”、u32 存档字节数
//   记录区：每条记录 = u32 aux（时间适配层执行的子步数，其余入口为 0） + 节点位置 + 无缩放矩阵 + 缩放矩阵
//           + 终端无缩放矩阵 + 终端缩放矩阵（即 tu::Output::bytes 的排布）
//   关键帧区：各关键帧 miyura_save_state 的字节，按表顺序拼接
// 输入侧不使用任何超越函数：波形用整数相位 + 单精度四则，旋转用有理参数化，保证输入在任何平台逐位相同。
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <string>
#include <vector>

#include "core/myr_sha256.h"
#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

namespace {

const uint32_t NONE = MIYURA_BONE_ID_NONE;
const char* const kMagic = "SYGOLD1";  // 连同结尾 '\0' 共 8 字节

// ---------------------------------------------------------------------------------------------- 输入合成工具
// 周期波形：值域 [-1, 1]，只用整数与单精度四则运算
float wave(int i, int period) {
    float ph = static_cast<float>(i % period) / static_cast<float>(period);
    float x = 2.0f * ph - 1.0f;
    float a = x < 0.0f ? -x : x;
    return 4.0f * x * (1.0f - a);
}

// 有理参数化旋转：t = tan(角度 / 2)
MiyuraMat4x4 rot_z_t(float t, float tx, float ty, float tz) {
    MiyuraMat4x4 m = mat_translate(tx, ty, tz);
    float d = 1.0f + t * t;
    float c = (1.0f - t * t) / d, s = (2.0f * t) / d;
    m.m[0] = c; m.m[1] = -s;
    m.m[4] = s; m.m[5] = c;
    return m;
}
MiyuraMat4x4 rot_y_t(float t, float tx, float ty, float tz) {
    MiyuraMat4x4 m = mat_translate(tx, ty, tz);
    float d = 1.0f + t * t;
    float c = (1.0f - t * t) / d, s = (2.0f * t) / d;
    m.m[0] = c; m.m[2] = s;
    m.m[8] = -s; m.m[10] = c;
    return m;
}

MiyuraVec3 v3(float x, float y, float z) { return MiyuraVec3{x, y, z}; }

MiyuraStaticCollider scol(uint32_t type, uint32_t ba, uint32_t bb, float r, MiyuraVec3 a, MiyuraVec3 b) {
    MiyuraStaticCollider c{};
    c.type = type;
    c.bone_id_a = ba;
    c.bone_id_b = bb;
    c.radius = r;
    c.point_a = a;
    c.point_b = b;
    return c;
}

MiyuraResetPose pose(float x, float y, float z) { return MiyuraResetPose{{x, y, z}, {0.0f, 0.0f, 0.0f}}; }

std::vector<MiyuraResetPose> poses_dir(uint32_t N, float L, float dx, float dy) {
    std::vector<MiyuraResetPose> p;
    for (uint32_t k = 1; k < N; ++k) p.push_back(pose(dx * L * static_cast<float>(k), dy * L * static_cast<float>(k), 0.0f));
    return p;
}

MiyuraNodeRef nref(uint32_t c, uint32_t n, uint8_t term = 0) { return MiyuraNodeRef{c, n, term, {0, 0, 0}}; }

// ---------------------------------------------------------------------------------------------- 数据容器与序列化
struct Keyframe {
    uint32_t after_records;  // 保存时已记录的记录数
    std::vector<uint8_t> blob;
};

struct Golden {
    uint32_t nodes = 0, terms = 0;
    uint32_t rec_bytes = 0, rec_count = 0;
    std::vector<uint8_t> recs;
    std::vector<Keyframe> keys;
};

void put_u32(std::vector<uint8_t>& v, uint32_t x) {
    for (int i = 0; i < 4; ++i) v.push_back(static_cast<uint8_t>(x >> (8 * i)));
}

std::vector<uint8_t> serialize(const Golden& g) {
    std::vector<uint8_t> f;
    f.insert(f.end(), kMagic, kMagic + 8);
    put_u32(f, 1);
    put_u32(f, g.rec_count);
    put_u32(f, g.rec_bytes);
    put_u32(f, g.nodes);
    put_u32(f, g.terms);
    put_u32(f, static_cast<uint32_t>(g.keys.size()));
    for (auto& k : g.keys) {
        put_u32(f, k.after_records);
        put_u32(f, static_cast<uint32_t>(k.blob.size()));
    }
    f.insert(f.end(), g.recs.begin(), g.recs.end());
    for (auto& k : g.keys) f.insert(f.end(), k.blob.begin(), k.blob.end());
    return f;
}

// 把文件字节偏移翻译成可读位置
std::string locate(const std::vector<uint8_t>& ref, size_t off) {
    char b[256];
    auto rd = [&](size_t p) {
        uint32_t x = 0;
        for (int i = 0; i < 4; ++i) x |= static_cast<uint32_t>(ref[p + static_cast<size_t>(i)]) << (8 * i);
        return x;
    };
    if (ref.size() < 32) {
        std::snprintf(b, sizeof b, "file offset %zu (file too short)", off);
        return b;
    }
    uint32_t nrec = rd(12), rbytes = rd(16), nodes = rd(20), terms = rd(24), nkeys = rd(28);
    size_t hdr = 32 + 8 * static_cast<size_t>(nkeys);
    if (off < hdr) {
        std::snprintf(b, sizeof b, "header, file offset %zu", off);
        return b;
    }
    size_t recs_end = hdr + static_cast<size_t>(nrec) * rbytes;
    if (off < recs_end) {
        size_t rel = off - hdr;
        size_t r = rel / rbytes, in = rel % rbytes;
        const char* region = "aux(substeps)";
        size_t reg_off = in;
        if (in >= 4) {
            size_t q = in - 4;
            size_t n = nodes, t = terms;
            if (q < n * 12) { region = "node_positions"; reg_off = q; }
            else if (q < n * 12 + n * 64) { region = "node_matrices_unscaled"; reg_off = q - n * 12; }
            else if (q < n * 12 + n * 128) { region = "node_matrices_scaled"; reg_off = q - n * 12 - n * 64; }
            else if (q < n * 140 + t * 64) { region = "terminal_matrices_unscaled"; reg_off = q - n * 140; }
            else { region = "terminal_matrices_scaled"; reg_off = q - n * 140 - t * 64; }
        }
        std::snprintf(b, sizeof b, "record %zu (frame no. in scenario, 0-based), byte %zu in record, region %s +%zu, file offset %zu",
                      r, in, region, reg_off, off);
        return b;
    }
    size_t p = recs_end;
    for (uint32_t k = 0; k < nkeys; ++k) {
        size_t sz = rd(32 + 8 * static_cast<size_t>(k) + 4);
        if (off < p + sz) {
            std::snprintf(b, sizeof b, "keyframe %u (after %u records), byte %zu of %zu, file offset %zu", k,
                          rd(32 + 8 * static_cast<size_t>(k)), off - p, sz, off);
            return b;
        }
        p += sz;
    }
    std::snprintf(b, sizeof b, "beyond end of expected data, file offset %zu", off);
    return b;
}

std::string sha_hex(const std::vector<uint8_t>& v) {
    uint8_t d[32];
    miyura::sha256(v.data(), v.size(), d);
    static const char* hx = "0123456789abcdef";
    std::string s;
    for (uint8_t c : d) {
        s.push_back(hx[c >> 4]);
        s.push_back(hx[c & 15]);
    }
    return s;
}

// ---------------------------------------------------------------------------------------------- 驱动器
// 持有模型、实例与一个备用实例（每次关键帧都做“存档 -> 载入备用实例 -> 再存档”的往返自检）
// 冻结的 1.0 关键帧快照（默认模式由 check_scenario 在运行场景前填入；--regenerate 时为空）。按关键帧序号索引。
const std::vector<std::vector<uint8_t>>* g_frozen_keys = nullptr;

struct Rig {
    Model m;
    MiyuraInstance* inst = nullptr;
    MiyuraInstance* spare = nullptr;
    MiyuraInstance* legacy = nullptr;  // 载入冻结 1.0 快照后与 inst 并行续跑
    bool shadow = false;
    Golden* g;
    uint32_t nodes, terms;

    Rig(Model&& model, Golden* gold) : m(std::move(model)), g(gold) {
        m.finalize();
        MiyuraStatus s1 = miyura_create(&m.cfg, &inst);
        MiyuraStatus s2 = miyura_create(&m.cfg, &spare);
        MiyuraStatus s3 = miyura_create(&m.cfg, &legacy);
        CHECK_EQ(s1, MIYURA_OK);
        CHECK_EQ(s2, MIYURA_OK);
        CHECK_EQ(s3, MIYURA_OK);
        if (s1 != MIYURA_OK) inst = nullptr;
        if (s2 != MIYURA_OK) spare = nullptr;
        if (s3 != MIYURA_OK) legacy = nullptr;
        nodes = total_nodes(m);
        terms = total_terminals(m);
        if (g->nodes == 0) {
            g->nodes = nodes;
            g->terms = terms;
        }
        CHECK_EQ(g->nodes, nodes);
        CHECK_EQ(g->terms, terms);
    }
    ~Rig() {
        if (inst) miyura_destroy(inst);
        if (spare) miyura_destroy(spare);
        if (legacy) miyura_destroy(legacy);
    }
    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;

    bool ok() const { return inst != nullptr && spare != nullptr && legacy != nullptr; }

    void set_deferred(int32_t n) {
        miyura_set_deferred_warmup(inst, n);
        if (shadow) miyura_set_deferred_warmup(legacy, n);
    }

    // 影子实例（已载入冻结 1.0 快照）上重复同一调用，并要求返回码与输出逐位相同
    void shadow_check(MiyuraStatus st, const Output& o, MiyuraStatus st2, const Output& o2) {
        CHECK_EQ(st2, st);
        if (st == MIYURA_OK && st2 == MIYURA_OK) CHECK(o2.bytes() == o.bytes());
    }

    void capture(uint32_t aux, const Output& o) {
        std::vector<uint8_t> b = o.bytes();
        std::vector<uint8_t> rec;
        put_u32(rec, aux);
        rec.insert(rec.end(), b.begin(), b.end());
        if (g->rec_bytes == 0) g->rec_bytes = static_cast<uint32_t>(rec.size());
        CHECK_EQ(static_cast<uint32_t>(rec.size()), g->rec_bytes);
        g->recs.insert(g->recs.end(), rec.begin(), rec.end());
        ++g->rec_count;
    }

    Output fresh_output() const {
        Output o(nodes, terms);
        o.fill(0xAB);
        return o;
    }

    MiyuraStatus step(const Frame& f) {
        Output o = fresh_output();
        MiyuraStatus st = miyura_step(inst, &f.in, &o.out);
        CHECK_EQ(st, MIYURA_OK);
        if (st == MIYURA_OK) capture(0, o);
        if (shadow) {
            Output o2 = fresh_output();
            shadow_check(st, o, miyura_step(legacy, &f.in, &o2.out), o2);
        }
        return st;
    }

    MiyuraStatus warmup(const Frame& f, uint32_t rounds, bool with_out) {
        MiyuraWarmupInput w{};
        w.struct_size = sizeof w;
        w.role_wind = f.in.role_wind;
        w.external_parent_count = f.in.external_parent_count;
        w.chain_count = f.in.chain_count;
        w.collision_bone_count = f.in.collision_bone_count;
        w.dynamic_collider_count = f.in.dynamic_collider_count;
        w.external_parent_transforms = f.in.external_parent_transforms;
        w.chains = f.in.chains;
        w.collision_bones = f.in.collision_bones;
        w.dynamic_colliders = f.in.dynamic_colliders;
        Output o = fresh_output();
        MiyuraStatus st = miyura_warmup(inst, &w, rounds, with_out ? &o.out : nullptr);
        CHECK_EQ(st, MIYURA_OK);
        if (st == MIYURA_OK && with_out) capture(0, o);
        if (shadow) {
            Output o2 = fresh_output();
            shadow_check(st, o, miyura_warmup(legacy, &w, rounds, with_out ? &o2.out : nullptr), o2);
        }
        return st;
    }

    MiyuraStatus advance(const Frame& f, float delta, uint8_t pause, uint8_t skip, uint8_t force) {
        MiyuraTimeAdvanceInput a{};
        a.struct_size = sizeof a;
        a.pause = pause;
        a.skip = skip;
        a.force_teleport_reset = force;
        a.role_wind = f.in.role_wind;
        a.external_parent_count = f.in.external_parent_count;
        a.chain_count = f.in.chain_count;
        a.collision_bone_count = f.in.collision_bone_count;
        a.dynamic_collider_count = f.in.dynamic_collider_count;
        a.external_parent_transforms = f.in.external_parent_transforms;
        a.chains = f.in.chains;
        a.collision_bones = f.in.collision_bones;
        a.dynamic_colliders = f.in.dynamic_colliders;
        Output o = fresh_output();
        uint32_t subs = 0xDEADBEEFu;
        MiyuraStatus st = miyura_advance_time(inst, delta, &a, &o.out, &subs);
        CHECK_EQ(st, MIYURA_OK);
        if (st == MIYURA_OK) capture(subs, o);
        if (shadow) {
            Output o2 = fresh_output();
            uint32_t subs2 = 0xDEADBEEFu;
            shadow_check(st, o, miyura_advance_time(legacy, delta, &a, &o2.out, &subs2), o2);
            CHECK_EQ(subs2, subs);
        }
        return st;
    }

    void keyframe() {
        uint32_t sz = 0;
        CHECK_EQ(miyura_query_state_size(inst, &sz), MIYURA_OK);
        std::vector<uint8_t> blob(sz);
        CHECK_EQ(miyura_save_state(inst, blob.data(), sz), MIYURA_OK);
        // 往返自检：载入同模型的另一个实例后再存档，字节必须相同
        if (spare) {
            CHECK_EQ(miyura_load_state(spare, blob.data(), sz), MIYURA_OK);
            std::vector<uint8_t> again(sz);
            CHECK_EQ(miyura_save_state(spare, again.data(), sz), MIYURA_OK);
            CHECK(again == blob);
        }
        // 冻结 1.0 快照（abi_minor == 0、无元信息区）载入 v1.1 实例：成功，存档与运行实例逐字节相同；
        // 此后每次调用都在 legacy 上重放并逐位比对输出（shadow）
        if (g_frozen_keys && legacy && g->keys.size() < g_frozen_keys->size()) {
            const std::vector<uint8_t>& fz = (*g_frozen_keys)[g->keys.size()];
            CHECK_EQ(miyura_load_state(legacy, fz.data(), static_cast<uint32_t>(fz.size())), MIYURA_OK);
            std::vector<uint8_t> re(sz);
            CHECK_EQ(miyura_save_state(legacy, re.data(), sz), MIYURA_OK);
            CHECK(re == blob);
            shadow = true;
        }
        g->keys.push_back(Keyframe{g->rec_count, std::move(blob)});
    }
};

// 为模型静态碰撞体引用的每根骨骼补一个变换（由 fn 给出）
void add_bones(Frame& f, const Model& m, const std::function<MiyuraMat4x4(uint32_t)>& fn) {
    std::vector<uint32_t> ids;
    auto add = [&](uint32_t id) {
        if (id == NONE) return;
        for (uint32_t x : ids)
            if (x == id) return;
        ids.push_back(id);
    };
    for (auto* v : {&m.prim, &m.sec})
        for (auto& cv : *v)
            for (auto& c : cv) {
                add(c.bone_id_a);
                add(c.bone_id_b);
            }
    for (uint32_t id : ids) f.bones.push_back(MiyuraBoneTransform{id, fn(id)});
}

// ---------------------------------------------------------------------------------------------- 场景 1
// 单链 MANUAL_ONLY：摆动父变换、环境风、逐节点外力、方向力、地面；200 帧，变步长。
Golden scenario_s1() {
    Golden g;
    Model m = hanging_chain(6, 0.1f);
    MiyuraChainDesc& c = m.chains[0];
    c.wind_coeff = 1.0f;
    c.directional_force_dir_local = v3(0.0f, 0.0f, 1.0f);
    for (size_t i = 0; i < m.nodes[0].size(); ++i) {
        MiyuraNodeDesc& n = m.nodes[0][i];
        n.weight = 1.0f + 0.25f * static_cast<float>(i);
        n.inertia_cancel = 0.05f * static_cast<float>(i);
        n.directional_force_mag = 0.0003f;
        n.directional_force_scale = 1.0f;
    }
    Rig r(std::move(m), &g);
    if (!r.ok()) return g;
    const uint32_t N = 6;
    for (int i = 1; i <= 200; ++i) {
        float dt = (i % 50 == 0) ? 0.5f : 1.0f;
        Frame f = make_frame(r.m, static_cast<uint64_t>(i), dt);
        f.parents[0] = rot_z_t(0.2f * wave(i, 90), 0.3f * wave(i, 70), 1.0f, 0.05f * wave(i, 110));
        f.in.role_wind = v3(0.2f * wave(i, 40), 0.0f, 0.1f * wave(i, 57));
        f.ctl[0].ground_rect = MiyuraGroundRect{-1.0f, -1.0f, 2.0f, 2.0f, 0.52f, -100.0f};
        if (i == 1) {
            f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
            f.poses[0] = poses_dir(N, 0.1f, 0.0f, -1.0f);
        }
        if (i >= 60 && i <= 80)
            for (uint32_t k = 1; k < N; ++k) f.forces[0].push_back(v3(0.003f * static_cast<float>(k), 0.0f, 0.001f));
        f.finalize();
        r.step(f);
        if (i % 50 == 0) r.keyframe();
    }
    return g;
}

// ---------------------------------------------------------------------------------------------- 场景 2
// 单链 + 静态球、胶囊、平面、OBB、二级环境球 + 动态 AABB 与动态球；200 帧。
Model s2_model() {
    Model m = hanging_chain(6, 0.1f);
    m.chains[0].wind_coeff = 1.0f;
    m.prim[0].push_back(scol(MIYURA_COLLIDER_SPHERE, 7, NONE, 0.05f, v3(0, 0, 0), v3(0, 0, 0)));
    m.prim[0].push_back(scol(MIYURA_COLLIDER_CAPSULE, 8, 9, 0.03f, v3(0, 0, 0), v3(0, 0, 0)));
    m.prim[0].push_back(scol(MIYURA_COLLIDER_PLANE, 10, NONE, 0.0f, v3(0, 0, 0), v3(0, 0, 1)));
    m.prim[0].push_back(scol(MIYURA_COLLIDER_BOX, 11, NONE, 0.01f, v3(-0.04f, -0.04f, -0.04f), v3(0.04f, 0.04f, 0.04f)));
    m.sec[0].push_back(scol(MIYURA_COLLIDER_SPHERE, 12, NONE, 0.06f, v3(0, 0, 0), v3(0, 0, 0)));
    m.finalize();
    return m;
}

Golden scenario_s2_impl(uint8_t skip_static) {
    Golden g;
    Rig r(s2_model(), &g);
    if (!r.ok()) return g;
    const uint32_t N = 6;
    for (int i = 1; i <= 200; ++i) {
        Frame f = make_frame(r.m, static_cast<uint64_t>(i), 1.0f);
        f.parents[0] = rot_z_t(0.1f * wave(i, 90), 0.05f * wave(i, 70), 1.0f, 0.0f);
        f.in.role_wind = v3(0.1f * wave(i, 40), 0.0f, -0.15f * (0.5f + 0.5f * wave(i, 64)));
        add_bones(f, r.m, [i](uint32_t id) {
            switch (id) {
                case 7: return mat_translate(0.04f + 0.05f * wave(i, 60), 0.8f, 0.0f);
                case 8: return mat_translate(-0.06f, 0.62f, 0.0f);
                case 9: return mat_translate(-0.06f + 0.02f * wave(i, 45), 0.45f, 0.02f);
                case 10: return mat_translate(0.0f, 0.0f, -0.08f);
                case 11: return rot_z_t(0.3f * wave(i, 80), 0.07f, 0.7f, 0.02f);
                default: return mat_translate(-0.05f, 0.85f, 0.0f);  // 12
            }
        });
        float x0 = 0.02f + 0.05f * wave(i, 50);
        f.dyn.push_back(MiyuraDynamicCollider{MIYURA_COLLIDER_BOX, 0.0f, 0.4f, v3(x0, 0.55f, -0.05f), v3(x0 + 0.06f, 0.62f, 0.05f)});
        f.dyn.push_back(MiyuraDynamicCollider{MIYURA_COLLIDER_SPHERE, 0.04f, 0.2f, v3(-0.06f, 0.5f + 0.1f * wave(i, 30), 0.0f), v3(0, 0, 0)});
        f.ctl[0].dynamic_collider_offset = (i > 150) ? 1u : 0u;
        f.ctl[0].dynamic_collider_count = (i > 150) ? 1u : 2u;
        f.ctl[0].enable_secondary_env = (i <= 100) ? 1 : 0;
        f.ctl[0].skip_static_collision = skip_static;
        if (i == 1) {
            f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
            f.poses[0] = poses_dir(N, 0.1f, 0.0f, -1.0f);
        }
        f.finalize();
        r.step(f);
        if (i % 50 == 0) r.keyframe();
    }
    return g;
}
Golden scenario_s2() { return scenario_s2_impl(0); }

// ---------------------------------------------------------------------------------------------- 场景 3
// 群组：链 0（外部，5 节点）、链 1（依附链 0 末节点，4 节点，终端骨骼）、链 2（外部，4 节点，目标链 0、
// 线段碰撞 collision_mode = 2、同伴 (1,2)、朝向参考）；250 帧。
Model s3_model() {
    Model m;
    m.add_chain(5, 0.1f);
    uint32_t c1 = m.add_chain(4, 0.1f);
    m.chains[c1].has_external_parent = 0;
    m.chains[c1].parent_ref = nref(0, 4);
    m.chains[c1].has_terminal_bone = 1;
    m.chains[c1].terminal_length = 0.1f;
    m.chains[c1].stage_a_refresh_matrices = 1;
    uint32_t c2 = m.add_chain(4, 0.1f);
    m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[0].first_pass_priority = 0;
    m.chains[c1].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[c2].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
    m.chains[c2].target_chain_index = 0;
    m.chains[c2].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    for (auto& ch : m.chains) ch.wind_coeff = 1.0f;
    m.comps[c2][1].push_back(MiyuraCompanionRef{1, 2});
    m.prim[c2].push_back(scol(MIYURA_COLLIDER_SPHERE, 7, NONE, 0.05f, v3(0, 0, 0), v3(0, 0, 0)));
    // 朝向参考：链 2 节点 2，以及链 0 节点 1，目标含终端骨骼
    MiyuraOrientRefDesc& o2 = m.nodes[c2][1].orient_ref;
    o2.enabled = 1;
    o2.target_n = nref(2, 2);
    o2.target_u = nref(0, 1);
    o2.target_d = nref(1, 0, 1);
    o2.target_l = nref(1, 1);
    o2.target_r = nref(1, 2);
    o2.local_correction = mat_identity();
    MiyuraOrientRefDesc& o0 = m.nodes[0][0].orient_ref;
    o0.enabled = 1;
    o0.target_n = nref(0, 1);
    o0.target_u = nref(0, 0);
    o0.target_d = nref(1, 0, 1);
    o0.target_l = nref(1, 1);
    o0.target_r = nref(2, 1);
    o0.local_correction = rot_z_t(0.2f, 0.0f, 0.0f, 0.0f);
    m.finalize();
    return m;
}

Golden scenario_s3() {
    Golden g;
    Rig r(s3_model(), &g);
    if (!r.ok()) return g;
    for (int i = 1; i <= 250; ++i) {
        float dt = (i >= 100 && i < 110) ? 0.5f : 1.0f;
        Frame f = make_frame(r.m, static_cast<uint64_t>(i), dt);
        f.parents[0] = rot_z_t(0.15f * wave(i, 90), 0.05f * wave(i, 60), 1.0f, 0.0f);
        f.parents[1] = rot_z_t(-0.1f * wave(i, 77), 0.2f + 0.04f * wave(i, 50), 1.0f, 0.0f);
        f.in.role_wind = v3(0.15f * wave(i, 40), 0.0f, 0.1f * wave(i, 53));
        add_bones(f, r.m, [i](uint32_t) { return mat_translate(0.2f + 0.03f * wave(i, 55), 0.75f, 0.0f); });
        f.dyn.push_back(MiyuraDynamicCollider{MIYURA_COLLIDER_SPHERE, 0.04f, 0.3f, v3(0.1f, 0.7f + 0.1f * wave(i, 42), 0.0f), v3(0, 0, 0)});
        f.ctl[0].dynamic_collider_offset = 0;
        f.ctl[0].dynamic_collider_count = 1;
        if (i == 1) {
            f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
            f.poses[0] = poses_dir(5, 0.1f, 0.0f, -1.0f);
            f.ctl[1].reset_mode = MIYURA_RESET_POSE_LIST;
            f.poses[1] = poses_dir(4, 0.1f, 1.0f, 0.0f);
            f.ctl[2].reset_mode = MIYURA_RESET_POSE_LIST;
            f.poses[2] = poses_dir(4, 0.1f, 0.0f, -1.0f);
        }
        f.finalize();
        r.step(f);
        if (i % 50 == 0) r.keyframe();
    }
    return g;
}

// ---------------------------------------------------------------------------------------------- 场景 4
// 生命周期：立即预热 60 轮（带输出）后步进；中途延迟预热；带列表 / 无列表重置；跳过；暂停；零步长与 -0.0f；
// 移动抵消覆盖值；中途立即预热；负数延迟预热。两条独立链（链 0 的 move_cancel = -1 哨兵取覆盖值）。
Model s4_model() {
    Model m = hanging_chain(5, 0.1f);
    m.add_chain(4, 0.1f);
    for (auto& ch : m.chains) ch.wind_coeff = 1.0f;
    m.chains[0].move_cancel = -1.0f;
    m.chains[1].move_cancel = 0.5f;
    m.finalize();
    return m;
}

Golden scenario_s4() {
    Golden g;
    Rig r(s4_model(), &g);
    if (!r.ok()) return g;
    const Model& m = r.m;
    auto build = [&](int i, int n, float dt) {
        Frame f = make_frame(m, static_cast<uint64_t>(n), dt);
        float jump = (i >= 210) ? 0.5f : 0.0f;  // 210 帧起父变换整体平移 0.5（大幅移动）
        f.parents[0] = rot_z_t(0.15f * wave(i, 90), 0.2f * wave(i, 70) + jump, 1.0f, 0.0f);
        f.parents[1] = rot_z_t(-0.1f * wave(i, 77), 0.4f + 0.1f * wave(i, 61), 1.0f, 0.0f);
        f.in.role_wind = v3(0.2f * wave(i, 40), 0.0f, 0.1f * wave(i, 53));
        f.ctl[0].move_cancel_override = (i >= 200 && i < 260) ? 0.25f * static_cast<float>((i / 10) % 5) : 0.0f;
        return f;
    };
    // 立即预热（带输出）：预热输入的 reset_mode 与 move_cancel_override 取默认
    {
        Frame w = build(0, 1, 1.0f);
        w.ctl[0].move_cancel_override = 0.0f;
        w.finalize();
        r.warmup(w, 60, true);
    }
    uint64_t n = 0;  // 已完成（非跳过）步数
    auto next = [&](int i, float dt) { return build(i, static_cast<int>(n) + 1, dt); };
    for (int i = 1; i <= 260; ++i) {
        float dt = 1.0f;
        uint8_t pause = 0, skip = 0;
        if (i == 40) r.set_deferred(20);   // 下一步（本帧）触发延迟预热
        if (i == 230) r.set_deferred(-3);  // 非正值：不触发
        if (i >= 150 && i < 160) pause = 1;
        if (i >= 170 && i < 180) dt = 0.0f;
        if (i == 185) dt = -0.0f;
        if (i == 250) {
            // 中途立即预热（无输出），随后照常步进
            Frame w = next(i, 1.0f);
            w.ctl[0].move_cancel_override = 0.0f;
            w.finalize();
            r.warmup(w, 10, false);
        }
        Frame f = next(i, dt);
        f.in.pause = pause;
        if (i == 80) {
            f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
            f.poses[0] = poses_dir(5, 0.1f, 0.7f, -0.7f);
        }
        if (i == 120) f.ctl[1].reset_mode = MIYURA_RESET_SAVED_POSE;
        if (i == 156) f.ctl[1].reset_mode = MIYURA_RESET_SAVED_POSE;  // 暂停帧上的重置
        if (i == 172) f.ctl[0].reset_mode = MIYURA_RESET_SAVED_POSE;  // 零步长帧上的重置
        f.finalize();
        if (i == 100) {
            Frame fs = f;
            fs.in.skip = 1;
            fs.finalize();
            r.step(fs);  // 跳过帧：不计步，输出为当前输出
        }
        if (r.step(f) == MIYURA_OK) ++n;
        if (i % 40 == 0 || i == 260) r.keyframe();
    }
    return g;
}

// ---------------------------------------------------------------------------------------------- 场景 5
// 时间适配层：策略 2（FIXED_SUBSTEP_INTERP）160 次调用（变帧率、瞬移、暂停、强制瞬移、跳过），
// 再用独立实例跑策略 3（VARIABLE_DIRECT）100 次调用。两段输出形状相同，记录在同一文件内。
Model s5_model(uint32_t policy) {
    Model m = hanging_chain(5, 0.1f);
    m.chains[0].wind_coeff = 1.0f;
    MiyuraTimeAdapterConfig& t = m.cfg.time_adapter;
    t.policy = policy;
    t.ref_frame_rate_hz = 60.0f;
    t.teleport_distance_threshold = 0.5f;
    t.teleport_angle_threshold_rad = 0.7f;
    if (policy == MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP) {
        t.fixed_step_ref_frames = 1.0f;
        t.max_substeps = 4;
    } else {
        t.max_substeps = 1;
        t.max_variable_step_ref_frames = 2.0f;
    }
    m.finalize();
    return m;
}

float s5_delta(int i, bool fixed) {
    static const float pat[8] = {1.0f / 60.0f, 1.0f / 30.0f, 1.0f / 45.0f, 1.0f / 144.0f,
                                 1.0f / 20.0f, 0.0f,         1.0f / 60.0f, 1.0f / 90.0f};
    float d = pat[i % 8];
    if (i == 100 || (!fixed && i == 50)) d = 0.2f;  // 超过子步上限 / 变步长上限
    return d;
}

void s5_segment(Golden* g, uint32_t policy, int calls) {
    const bool fixed = policy == MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    Rig r(s5_model(policy), g);
    if (!r.ok()) return;
    float xoff = 0.0f;
    float rot_bias = 0.0f;
    for (int i = 1; i <= calls; ++i) {
        if (i == 70) xoff += 1.0f;        // 平移瞬移
        if (i == 120) rot_bias = 1.0f;    // 旋转瞬移（t = 1，约 90 度）
        Frame f = make_frame(r.m, static_cast<uint64_t>(i), 1.0f);
        f.parents[0] = rot_z_t(rot_bias + 0.1f * wave(i, 80), xoff + 0.3f * wave(i, 50), 1.0f, 0.0f);
        f.in.role_wind = v3(0.2f * wave(i, 40), 0.0f, 0.1f * wave(i, 53));
        if (i == 1) {
            f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
            f.poses[0] = poses_dir(5, 0.1f, 0.0f, -1.0f);
        }
        f.finalize();
        uint8_t pause = (i >= 130 && i < 135) ? 1 : 0;
        uint8_t force = (i == 150) ? 1 : 0;
        uint8_t skip = (i == 155) ? 1 : 0;
        r.advance(f, s5_delta(i, fixed), pause, skip, force);
        if (i % 50 == 0) r.keyframe();
    }
}

Golden scenario_s5() {
    Golden g;
    s5_segment(&g, MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP, 160);
    s5_segment(&g, MIYURA_TIME_POLICY_VARIABLE_DIRECT, 100);
    return g;
}

// ---------------------------------------------------------------------------------------------- 场景表与文件
struct Scenario {
    const char* name;
    Golden (*run)();
};
const Scenario kScenarios[] = {
    {"s1_single_manual", scenario_s1},
    {"s2_colliders", scenario_s2},
    {"s3_group", scenario_s3},
    {"s4_lifecycle", scenario_s4},
    {"s5_time_adapter", scenario_s5},
};

std::string data_dir() { return std::string(MIYURA_TEST_DATA_DIR) + "/golden_v1"; }
std::string file_of(const char* name) { return data_dir() + "/" + name + ".bin"; }
std::string manifest_path() { return data_dir() + "/manifest.txt"; }

bool read_file(const std::string& p, std::vector<uint8_t>* out) {
    std::ifstream in(p, std::ios::binary);
    if (!in) return false;
    out->assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    return true;
}

// 冻结文件（1.0 格式关键帧）的解析结果
struct Frozen {
    uint32_t rec_count = 0, rec_bytes = 0, nodes = 0, terms = 0;
    std::vector<uint32_t> after;                // 每个关键帧此前已记录的记录数
    std::vector<uint8_t> recs;                  // 记录区
    std::vector<std::vector<uint8_t>> keys;     // 每个关键帧的 1.0 快照字节
};

bool parse_frozen(const std::vector<uint8_t>& f, Frozen* z) {
    if (f.size() < 32 || std::memcmp(f.data(), kMagic, 8) != 0) return false;
    auto rd = [&](size_t p) {
        uint32_t x = 0;
        for (int i = 0; i < 4; ++i) x |= static_cast<uint32_t>(f[p + static_cast<size_t>(i)]) << (8 * i);
        return x;
    };
    z->rec_count = rd(12);
    z->rec_bytes = rd(16);
    z->nodes = rd(20);
    z->terms = rd(24);
    const uint32_t nk = rd(28);
    size_t hdr = 32 + 8 * static_cast<size_t>(nk);
    if (f.size() < hdr) return false;
    size_t recs_end = hdr + static_cast<size_t>(z->rec_count) * z->rec_bytes;
    if (f.size() < recs_end) return false;
    z->recs.assign(f.begin() + static_cast<long>(hdr), f.begin() + static_cast<long>(recs_end));
    size_t p = recs_end;
    for (uint32_t k = 0; k < nk; ++k) {
        z->after.push_back(rd(32 + 8 * static_cast<size_t>(k)));
        size_t sz = rd(32 + 8 * static_cast<size_t>(k) + 4);
        if (f.size() < p + sz) return false;
        z->keys.emplace_back(f.begin() + static_cast<long>(p), f.begin() + static_cast<long>(p + sz));
        p += sz;
    }
    return p == f.size();
}

// 比对一个场景（关键帧只比对基础区；其余整体逐字节）。
// 逐帧输出记录区、记录数/字节数/节点数/终端数/关键帧数及位置整体逐字节相同；
// 每个关键帧：v1.1 快照 = 128 字节包头 + 基础区 + 112 字节元信息区（本场景无扩展），其基础区必须与冻结 1.0 快照的负载逐字节相同；
// 冻结快照确为 1.0 格式（abi_minor 0、flags 0）。冻结快照可载入 v1.1 实例且续跑逐位一致由 Rig::keyframe 断言（shadow）。
void check_scenario(const Scenario& sc) {
    std::vector<uint8_t> ref;
    if (!read_file(file_of(sc.name), &ref)) {
        tfw::report_fail(__FILE__, __LINE__, std::string("cannot read ") + file_of(sc.name) + " (run with --regenerate?)");
        return;
    }
    Frozen z;
    if (!parse_frozen(ref, &z)) {
        tfw::report_fail(__FILE__, __LINE__, std::string("cannot parse frozen file ") + sc.name);
        return;
    }
    g_frozen_keys = &z.keys;
    Golden g = sc.run();
    g_frozen_keys = nullptr;
    CHECK(g.rec_count >= 120 && g.rec_count <= 300);
    CHECK(!g.keys.empty());
    CHECK_EQ(g.rec_count, z.rec_count);
    CHECK_EQ(g.rec_bytes, z.rec_bytes);
    CHECK_EQ(g.nodes, z.nodes);
    CHECK_EQ(g.terms, z.terms);
    CHECK_EQ(g.keys.size(), z.keys.size());
    long where = 0;
    ++tfw::checks();
    if (!tfw::bytes_equal(g.recs, z.recs, &where)) {
        size_t lim = std::min(g.recs.size(), z.recs.size());
        size_t d = 0;
        while (d < lim && g.recs[d] == z.recs[d]) ++d;
        tfw::report_fail(__FILE__, __LINE__,
                         std::string("scenario ") + sc.name + ": per-frame output differs from frozen data. " +
                             locate(ref, 32 + 8 * z.keys.size() + d));
    }
    const size_t nk = std::min(g.keys.size(), z.keys.size());
    for (size_t k = 0; k < nk; ++k) {
        const std::vector<uint8_t>& now = g.keys[k].blob;
        const std::vector<uint8_t>& fz = z.keys[k];
        CHECK_EQ(g.keys[k].after_records, z.after[k]);
        // 冻结快照是 1.0 格式
        CHECK(fz.size() > 128);
        if (fz.size() <= 128) continue;
        CHECK(fz[0x12] == 0 && fz[0x13] == 0);  // abi_minor == 0
        CHECK(fz[0x20] == 0 && fz[0x21] == 0 && fz[0x22] == 0 && fz[0x23] == 0);  // flags == 0
        // v1.1：128 + 基础区 + 112（无扩展区），基础区逐字节等于冻结负载
        CHECK_EQ(now.size(), fz.size() + 112);
        if (now.size() != fz.size() + 112) continue;
        const long d = tfw::first_diff(now.data() + 128, fz.data() + 128, fz.size() - 128);
        ++tfw::checks();
        if (d >= 0)
            tfw::report_fail(__FILE__, __LINE__,
                             std::string("scenario ") + sc.name + ": keyframe " + std::to_string(k) +
                                 " base region differs from frozen 1.0 snapshot at payload byte " + std::to_string(d));
    }
}

}  // namespace

TEST(m8_golden_s1_single_manual) { check_scenario(kScenarios[0]); }
TEST(m8_golden_s2_colliders) { check_scenario(kScenarios[1]); }
TEST(m8_golden_s3_group) { check_scenario(kScenarios[2]); }
TEST(m8_golden_s4_lifecycle) { check_scenario(kScenarios[3]); }
TEST(m8_golden_s5_time_adapter) { check_scenario(kScenarios[4]); }

// manifest.txt 与数据文件一致（防止数据文件被单独改动或截断）
TEST(m8_golden_manifest_matches_files) {
    std::vector<uint8_t> mb;
    if (!read_file(manifest_path(), &mb)) {
        tfw::report_fail(__FILE__, __LINE__, "cannot read " + manifest_path());
        return;
    }
    std::string text(mb.begin(), mb.end());
    size_t listed = 0;
    size_t pos = 0;
    while (pos < text.size()) {
        size_t e = text.find('\n', pos);
        if (e == std::string::npos) e = text.size();
        std::string line = text.substr(pos, e - pos);
        pos = e + 1;
        if (line.empty() || line[0] == '#') continue;
        char name[128], hex[80];
        unsigned long long bytes = 0;
        if (std::sscanf(line.c_str(), "%127s %llu %79s", name, &bytes, hex) != 3) {
            tfw::report_fail(__FILE__, __LINE__, "bad manifest line: " + line);
            continue;
        }
        ++listed;
        std::vector<uint8_t> f;
        CHECK(read_file(data_dir() + "/" + name, &f));
        CHECK_EQ(static_cast<unsigned long long>(f.size()), bytes);
        CHECK(sha_hex(f) == std::string(hex));
    }
    CHECK_EQ(listed, sizeof kScenarios / sizeof kScenarios[0]);
}

// 保险：场景 2 的静态碰撞体确实参与计算（关闭静态碰撞后输出不同），避免黄金数据对碰撞路径“空转”
TEST(m8_golden_s2_static_colliders_are_exercised) {
    Golden a = scenario_s2_impl(0), b = scenario_s2_impl(1);
    CHECK_EQ(a.rec_count, b.rec_count);
    CHECK(a.recs != b.recs);
}

// 同一进程内两次生成逐位相同（的进程内部分；跨进程由“默认模式连续运行”覆盖）
TEST(m8_golden_generation_repeatable) {
    for (const Scenario& sc : kScenarios) {
        Golden a = sc.run(), b = sc.run();
        CHECK(serialize(a) == serialize(b));
    }
}

// 核心现在写出 v1.1 快照（包头 abi_minor/flags 与 112 字节元信息区异于 1.0）。--regenerate 会把这些冻结的 1.0 数据
// 改写成 v1.1 格式，违背“冻结”；因此默认拒绝，只有显式追加 --force-v11-format 才执行。
static int regenerate(bool force) {
    if (!force) {
        std::printf(
            "refusing to --regenerate: the frozen golden data are version-1.0 snapshots and must stay byte-identical "
            ".\n");
        return 1;
    }
    namespace fs = std::filesystem;
    fs::create_directories(data_dir());
    std::string manifest =
        "# Miyura frozen-profile golden data, reference profile v1.\n"
        "# Regenerate only when the reference profile v1 behaviour is changed on purpose,\n"
        "# and say why in the commit message. Format: <file> <bytes> <sha256>\n";
    for (const Scenario& sc : kScenarios) {
        Golden g = sc.run();
        std::vector<uint8_t> bytes = serialize(g);
        std::ofstream out(file_of(sc.name), std::ios::binary | std::ios::trunc);
        out.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        out.close();
        if (!out) {
            std::printf("failed writing %s\n", file_of(sc.name).c_str());
            return 1;
        }
        manifest += std::string(sc.name) + ".bin " + std::to_string(bytes.size()) + " " + sha_hex(bytes) + "\n";
        std::printf("wrote %s.bin: %zu bytes, %u records, %zu keyframes\n", sc.name, bytes.size(), g.rec_count, g.keys.size());
    }
    std::ofstream mo(manifest_path(), std::ios::binary | std::ios::trunc);
    mo << manifest;
    mo.close();
    if (!mo) return 1;
    std::printf("wrote manifest.txt\n");
    return tfw::failures() == 0 ? 0 : 1;
}

// ---------------------------------------------------------------------------------------------- 受控重生成（1.0 快照格式）
// D1有意改变了“未预热首帧”的核心输出只重新生成 s2_colliders 与 s3_group。
// 冻结数据必须保持 1.0 快照格式，所以这里把核心写出的 v1.1 关键帧转成 1.0 格式：
//   v1.1 = 128 字节包头 + 基础区 + 112 字节元信息区（无扩展）；1.0 = 128 字节包头 + 基础区。
//   包头改写：总长、abi_minor = 0、flags = 0；包头两段摘要取基础区内嵌的创建期摘要（1.0 不变量，原第 10 步）；
//   校验和 = SHA-256(负载) 的前 16 字节。其余包头字节原样保留。
// 转换器自检：对未受 D1 影响的 s1/s4/s5，该模式必须逐字节复现 tests/data 里的冻结文件（见提交说明）。
bool to_v10_blob(const std::vector<uint8_t>& b, std::vector<uint8_t>* out, std::string* why) {
    const size_t kHdr = 128, kMeta = 112;
    auto rd32 = [&](size_t p) {
        uint32_t x = 0;
        for (int i = 0; i < 4; ++i) x |= static_cast<uint32_t>(b[p + static_cast<size_t>(i)]) << (8 * i);
        return x;
    };
    if (b.size() < kHdr + kMeta) { *why = "snapshot too short"; return false; }
    if (rd32(0x0C) != b.size()) { *why = "total size field mismatch"; return false; }
    if (b[0x12] != 1 || b[0x13] != 0) { *why = "not an abi_minor == 1 snapshot"; return false; }
    if (rd32(0x20) != 2u) { *why = "flags != META_REGION_PRESENT only (extensions present?)"; return false; }
    if (std::memcmp(b.data() + b.size() - kMeta, "SGTP", 4) != 0 || rd32(b.size() - kMeta + 8) != 0) {
        *why = "meta region missing or ext region non-empty";
        return false;
    }
    const size_t pl = b.size() - kHdr - kMeta;
    // 基础区内嵌创建期摘要的偏移：completed_steps(8) + deferred_warmup(4) + has_interp(1) + has_prev_ext(1) = 14
    const size_t kEmbModel = 14, kEmbConfig = 46;
    if (pl < kEmbConfig + 32) { *why = "payload too short"; return false; }
    const uint8_t* payload = b.data() + kHdr;
    if (std::memcmp(b.data() + 0x30, payload + kEmbModel, 32) != 0 || std::memcmp(b.data() + 0x50, payload + kEmbConfig, 32) != 0) {
        *why = "header digests differ from the embedded creation digests (hot-updated state is not representable in 1.0)";
        return false;
    }
    out->assign(b.begin(), b.begin() + static_cast<long>(kHdr + pl));
    auto wr32 = [&](size_t p, uint32_t x) {
        for (int i = 0; i < 4; ++i) (*out)[p + static_cast<size_t>(i)] = static_cast<uint8_t>(x >> (8 * i));
    };
    wr32(0x0C, static_cast<uint32_t>(kHdr + pl));
    (*out)[0x12] = 0;
    (*out)[0x13] = 0;
    wr32(0x20, 0u);
    uint8_t h[32];
    miyura::sha256(out->data() + kHdr, pl, h);
    std::memcpy(out->data() + 0x70, h, 16);
    return true;
}

// --regenerate-v10 <输出目录> <场景名...>：按 1.0 快照格式写出所列场景。输出目录等同 tests/data 时同步改写 manifest 里这些行。
static int regenerate_v10(const std::string& out_dir, const std::vector<std::string>& names) {
    namespace fs = std::filesystem;
    fs::create_directories(out_dir);
    std::vector<std::pair<std::string, std::string>> lines;  // 文件名 -> manifest 行
    for (const std::string& n : names) {
        const Scenario* sc = nullptr;
        for (const Scenario& c : kScenarios)
            if (n == c.name) sc = &c;
        if (!sc) {
            std::printf("unknown scenario %s\n", n.c_str());
            return 1;
        }
        Golden g = sc->run();
        for (Keyframe& k : g.keys) {
            std::vector<uint8_t> v10;
            std::string why;
            if (!to_v10_blob(k.blob, &v10, &why)) {
                std::printf("%s: cannot convert keyframe to 1.0 format: %s\n", sc->name, why.c_str());
                return 1;
            }
            k.blob = std::move(v10);
        }
        std::vector<uint8_t> bytes = serialize(g);
        const std::string path = out_dir + "/" + sc->name + ".bin";
        std::ofstream out(path, std::ios::binary | std::ios::trunc);
        out.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        out.close();
        if (!out) {
            std::printf("failed writing %s\n", path.c_str());
            return 1;
        }
        const std::string sh = sha_hex(bytes);
        std::printf("wrote %s: %zu bytes, %u records, %zu keyframes, sha256 %s\n", path.c_str(), bytes.size(), g.rec_count,
                    g.keys.size(), sh.c_str());
        lines.emplace_back(std::string(sc->name) + ".bin", std::string(sc->name) + ".bin " + std::to_string(bytes.size()) + " " + sh);
    }
    std::error_code ec;
    if (fs::exists(data_dir(), ec) && fs::equivalent(out_dir, data_dir(), ec)) {
        std::vector<uint8_t> mb;
        if (!read_file(manifest_path(), &mb)) {
            std::printf("cannot read manifest\n");
            return 1;
        }
        std::string text(mb.begin(), mb.end()), res;
        size_t pos = 0;
        while (pos < text.size()) {
            size_t e = text.find('\n', pos);
            if (e == std::string::npos) e = text.size();
            std::string line = text.substr(pos, e - pos);
            pos = e + 1;
            for (auto& kv : lines)
                if (line.compare(0, kv.first.size() + 1, kv.first + " ") == 0) line = kv.second;
            res += line + "\n";
        }
        std::ofstream mo(manifest_path(), std::ios::binary | std::ios::trunc);
        mo << res;
        mo.close();
        if (!mo) return 1;
        std::printf("updated manifest.txt lines for the listed scenarios\n");
    }
    return tfw::failures() == 0 ? 0 : 1;
}

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "--regenerate") == 0)
        return regenerate(argc > 2 && std::strcmp(argv[2], "--force-v11-format") == 0);
    if (argc > 3 && std::strcmp(argv[1], "--regenerate-v10") == 0) {
        std::vector<std::string> names;
        for (int i = 3; i < argc; ++i) names.emplace_back(argv[i]);
        return regenerate_v10(argv[2], names);
    }
    return tfw::run_all(argc, argv);
}
