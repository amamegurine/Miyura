// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 共用：X1/X6 测试的参数块构造、60 帧综合场景（重置、暂停、零步长、延迟/立即预热、策略 2 多子步、热更新、存档恢复）。
#pragma once

#include <cstdint>
#include <cstring>
#include <vector>

#include "core/myr_ext.h"
#include "core/myr_ext_points.h"
#include "core/myr_instance.h"
#include "myr_r3_common.h"
#include "miyura/miyura.h"
#include "miyura/miyura_field_codes.h"
#include "test_util.h"
#include "tfw.h"

namespace r4 {

using namespace tu;
using r3::Bytes;
using r3::Params;
using r3::Setup;

inline uint32_t fb(float f) { return tfw::fbits(f); }
inline float ff(uint32_t u) { return tfw::ffrom(u); }

// 基础模型（r3::build_base_model）：链 {4,3,3} 节点，T = 7，M = 3
constexpr uint32_t kT = 7, kM = 3;

// ---------------------------------------------------------------- X1 参数块
inline Params x1_block(const std::vector<float>& k, const std::vector<float>& d, const std::vector<float>& g) {
    Params p;
    p.w.push_back(static_cast<uint32_t>(16 + 4 * (k.size() + d.size() + g.size())));
    p.w.push_back(static_cast<uint32_t>(k.size()));
    p.w.push_back(static_cast<uint32_t>(d.size()));
    p.w.push_back(static_cast<uint32_t>(g.size()));
    for (float f : k) p.w.push_back(fb(f));
    for (float f : d) p.w.push_back(fb(f));
    for (float f : g) p.w.push_back(fb(f));
    return p;
}
inline std::vector<float> fill_n(uint32_t n, float v) { return std::vector<float>(n, v); }

// ---------------------------------------------------------------- X6 参数块
struct X6Chain {
    float dir[3] = {0.0f, -1.0f, 0.0f};
    float mag = 1.0f;
};
struct X6Att {
    float c[3] = {0.0f, 0.0f, 0.0f};
    float radius = -1.0f;
    float minf = 1.0f;
};
inline Params x6_block(const std::vector<X6Chain>& ch, const std::vector<X6Att>& att, uint32_t reserved = 0) {
    Params p;
    p.w.push_back(static_cast<uint32_t>(16 + 16 * ch.size() + 20 * att.size()));
    p.w.push_back(static_cast<uint32_t>(ch.size()));
    p.w.push_back(static_cast<uint32_t>(att.size()));
    p.w.push_back(reserved);
    for (const X6Chain& c : ch) {
        for (float f : c.dir) p.w.push_back(fb(f));
        p.w.push_back(fb(c.mag));
    }
    for (const X6Att& a : att) {
        for (float f : a.c) p.w.push_back(fb(f));
        p.w.push_back(fb(a.radius));
        p.w.push_back(fb(a.minf));
    }
    return p;
}

// ---------------------------------------------------------------- 帧与场景
inline uint64_t completed(const MiyuraInstance* inst) {
    return *miyura::make_state_view(inst->layout, inst->state).completed_steps;
}
inline MiyuraWarmupInput warm_of(const Frame& f) {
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
    return w;
}
inline void warm(MiyuraInstance* inst, const Model& m, uint32_t rounds) {
    Frame f = r3::mkframe(m, 0);
    MiyuraWarmupInput w = warm_of(f);
    CHECK_EQ(miyura_warmup(inst, &w, rounds, nullptr), MIYURA_OK);
}
// 基础区（排除创建期内嵌摘要）逐字节相等
inline bool base_eq(const MiyuraInstance* a, const MiyuraInstance* b) {
    const miyura::StateLayout& L = a->layout;
    return std::memcmp(a->state, b->state, L.model_digest) == 0 &&
           std::memcmp(a->state + L.chain_flags, b->state + L.chain_flags, L.float_end - L.chain_flags) == 0;
}

struct World {
    Setup base, hot;
    explicit World(const std::vector<std::pair<uint32_t, Params>>& exts) {
        r3::build_base_model(base.m);
        hot = base;
        r3::tweak_hot(hot.m);
        for (auto& e : exts) {
            base.add_ext(e.first, e.second);
            hot.add_ext(e.first, e.second);
        }
    }
};
struct ScenarioResult {
    std::vector<Bytes> outs;
    std::vector<int> st;
};
// 热更新用的参数块可替换：hot 世界里的扩展参数块由调用方预先设置（可与 base 不同，仅热字段）
inline void run_scenario(MiyuraInstance* inst, World& w, ScenarioResult* res) {
    const Model& m = w.base.m;
    Bytes saved;
    auto rec = [&](const Bytes& b, MiyuraStatus s) {
        res->outs.push_back(b);
        res->st.push_back(static_cast<int>(s));
    };
    warm(inst, m, 2);
    for (int i = 1; i <= 60; ++i) {
        const uint64_t idx = completed(inst) + 1;
        Frame f = r3::mkframe(m, idx, 1.0f);
        MiyuraStatus st = MIYURA_OK;
        Output o(total_nodes(m), total_terminals(m));
        o.fill(0xAB);
        if (i % 11 == 0) f.ctl[static_cast<size_t>(i % 3)].reset_mode = 1;
        if (i % 13 == 0) f.in.pause = 1;
        if (i % 7 == 0 && i % 13 != 0) f.in.dt = 0.0f;
        if (i == 15) CHECK_EQ(miyura_set_deferred_warmup(inst, 2), MIYURA_OK);
        if (i == 20) saved = r3::save(inst);
        if (i == 25) {
            warm(inst, m, 1);
            rec(r3::read_out(inst, m), MIYURA_OK);
        }
        if (i == 30 || i == 31 || i == 46) {
            const float delta = (i == 30) ? 2.5f / 64.0f : (i == 31 ? 5.0f / 64.0f : 0.0f);
            Frame af = r3::mkframe(m, 0);
            MiyuraTimeAdvanceInput a = r3::adv_of(af);
            if (i == 46) a.pause = 1;
            uint32_t subs = 0;
            st = miyura_advance_time(inst, i == 46 ? 3.0f / 64.0f : delta, &a, &o.out, &subs);
            rec(o.bytes(), st);
            res->st.push_back(static_cast<int>(subs));
            continue;
        }
        if (i == 35) CHECK_EQ(miyura_update_params(inst, w.hot.config(), nullptr), MIYURA_OK);
        if (i == 40) {
            CHECK_EQ(r3::load(inst, saved), MIYURA_OK);
            rec(r3::read_out(inst, m), MIYURA_OK);
            continue;
        }
        st = miyura_step(inst, &f.in, &o.out);
        rec(o.bytes(), st);
    }
}

// 输出摘要：以单帧步进后的全部输出字节
inline Bytes step_n(MiyuraInstance* inst, const Model& m, uint32_t n, float dt = 1.0f) {
    Bytes all;
    for (uint32_t i = 0; i < n; ++i) {
        Frame f = r3::mkframe(m, completed(inst) + 1, dt);
        Output o(total_nodes(m), total_terminals(m));
        o.fill(0xAB);
        CHECK_EQ(miyura_step(inst, &f.in, &o.out), MIYURA_OK);
        Bytes b = o.bytes();
        all.insert(all.end(), b.begin(), b.end());
    }
    return all;
}

// validate_config 的完整定位
struct Det {
    MiyuraStatus st;
    MiyuraErrorDetail d;
};
inline Det validate(const MiyuraInstanceConfig* c) {
    Det r;
    std::memset(&r.d, 0x5A, sizeof r.d);
    r.d.struct_size = sizeof r.d;
    r.st = miyura_validate_config(c, &r.d);
    return r;
}
inline bool loc_is(const Det& x, MiyuraStatus st, uint32_t ext_id, uint32_t local, int32_t elem, int32_t chain, int32_t node,
                   int32_t item = 0) {
    return x.st == st && x.d.status == st && x.d.stage == 9 && x.d.substage == 8 &&
           x.d.field_code == ((ext_id << 16) | local) && x.d.element_index == elem && x.d.chain_index == chain &&
           x.d.node_index == node && x.d.item_index == item;
}
inline bool loc_neg(const Det& x, MiyuraStatus st, uint32_t ext_id, uint32_t local) {
    return loc_is(x, st, ext_id, local, -1, -1, -1);
}

}  // namespace r4
