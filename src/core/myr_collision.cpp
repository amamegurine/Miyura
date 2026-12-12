// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 碰撞缓存刷新与点碰撞。单点形状方程见 collision.h。
#include "core/myr_collision.h"

#include <cstring>

#include "core/myr_stages.h"

namespace miyura {

namespace {

M4 to_m4(const MiyuraMat4x4& s) {
    M4 r;
    std::memcpy(r.m, s.m, sizeof r.m);
    return r;
}

void write_v3(float* d, V3 v) {
    d[0] = v.x;
    d[1] = v.y;
    d[2] = v.z;
}
V3 read_v3(const float* d) { return V3{d[0], d[1], d[2]}; }

// 刷新静态碰撞体 j（Model::colliders 下标）对应的缓存条目
void refresh_entry(Ctx& x, uint32_t j) {
    const ColliderParam& cp = x.m.colliders[j];
    float* e = x.S.cache + static_cast<size_t>(j) * CACHE_FLOATS;
    for (uint32_t i = 0; i < CACHE_FLOATS; ++i) e[i] = 0.0f;  // 未用浮点写 +0.0f
    uint32_t type = cp.type;
    const M4 MA = to_m4(x.inst->bone_slots[cp.slot_a]->transform);
    switch (cp.type) {
        case 1: {  // 球体
            write_v3(e, transform_point(MA, cp.a));
            e[6] = cp.r;
            break;
        }
        case 2:
        case 4: {  // 胶囊与椭球
            const M4 MB = to_m4(x.inst->bone_slots[cp.slot_b]->transform);
            V3 A = transform_point(MA, cp.a);
            V3 B = transform_point(MB, cp.b);
            V3 d = sub(B, A);
            float s = len2(d);  // ((dx·dx)+(dy·dy))+(dz·dz)
            float L = sqrt_f32(s);
            if (L < k::L_SHORT) {  // 降级为球体（1）(A, r_c)
                type = 1;
                write_v3(e, A);
            } else {
                write_v3(e, A);
                write_v3(e + 3, B);
            }
            e[6] = cp.r;
            break;
        }
        case 3: {  // 无限平面（不读骨骼 B）
            write_v3(e, transform_point(MA, cp.a));
            write_v3(e + 3, transform_dir(MA, cp.b));  // cp.b 为局部法向
            e[6] = cp.r;
            break;
        }
        default: {  // 5：局部 OBB（不读骨骼 B）
            for (int i = 0; i < 16; ++i) e[i] = MA.m[i];
            write_v3(e + 16, cp.a);
            write_v3(e + 19, cp.b);
            e[22] = cp.r;
            break;
        }
    }
    x.S.cache_type[j] = type;
}

}  // namespace

void refresh_collision_cache(Ctx& x, uint32_t c) {
    const ChainParam& ch = x.m.chains[c];
    for (uint32_t i = 0; i < ch.prim_count; ++i) refresh_entry(x, ch.prim_first + i);
    x.S.cache_valid[c * 2 + 0] = ch.prim_count;
    if (x.cc(c).enable_secondary_env == 1) {
        for (uint32_t i = 0; i < ch.sec_count; ++i) refresh_entry(x, ch.sec_first + i);
        x.S.cache_valid[c * 2 + 1] = ch.sec_count;
    } else {
        x.S.cache_valid[c * 2 + 1] = 0;  // 不改写二级条目
    }
}

// 无摩擦模式，遍历 cache_chain 的一层缓存
void point_collide_cache(Ctx& x, uint32_t cache_chain, int layer, uint32_t pc, uint32_t pi, float radius,
                         uint32_t owner_node) {
    const ChainParam& ch = x.m.chains[cache_chain];
    const uint32_t first = (layer == 0) ? ch.prim_first : ch.sec_first;
    const uint32_t count = x.S.cache_valid[cache_chain * 2 + (layer == 0 ? 0 : 1)];
    const uint32_t ix = x.idx(pc, pi);
    const uint32_t gate = (owner_node == MIYURA_INDEX_NONE) ? pi : owner_node;
    const V3 p_in = x.S.p[ix];
    V3 p = p_in;
    uint32_t hits = 0;
    for (uint32_t n = 0; n < count; ++n) {
        const uint32_t j = first + n;
        if (point_gate_skip(x.m.colliders[j], gate)) continue;  // +
        const float* e = x.S.cache + static_cast<size_t>(j) * CACHE_FLOATS;
        const uint32_t type = x.S.cache_type[j];
        V3 dp{};
        bool hit = false;
        if (type == 5) {
            float rc = e[22];
            float R = radius + rc;  // R = r_p + r_c
            M4 MA;
            std::memcpy(MA.m, e, sizeof MA.m);
            hit = point_obb(p, MA, read_v3(e + 16), read_v3(e + 19), R, &dp);
        } else {
            float rc = e[6];
            float R = radius + rc;
            V3 A = read_v3(e), B = read_v3(e + 3);
            switch (type) {
                case 1: hit = point_sphere(p, A, R, &dp); break;
                case 2: hit = point_capsule(p, A, B, R, &dp); break;
                case 3: hit = point_plane(p, A, B, R, &dp); break;  // [3..5] 为世界法向 n
                case 4: hit = point_ellipsoid(p, A, B, R, &dp); break;
                default: break;
            }
        }
        if (hit) {
            p = add(p, dp);  // 命中即刻更新 p
            ++hits;
        }
    }
    x.S.p[ix] = p;
    if (hits != 0 && x.first_zero(pc)) x.S.p_prev[ix] = add(x.S.p_prev[ix], sub(p, p_in));  // 首步推出不注入速度
    x.S.hit_count[ix] = x.S.hit_count[ix] + static_cast<float>(hits);  // 无命中加 +0.0f
    x.count(pc, layer == 0 ? ST_POINT_PRIMARY : ST_POINT_SECONDARY, hits);  // #1/#2，归被推节点所在链
}

// 动态附加点碰撞（带摩擦模式）
void point_collide_dynamic(Ctx& x, uint32_t c, uint32_t i) {
    const MiyuraChainFrameControl& cc = x.cc(c);
    const uint32_t ix = x.idx(c, i);
    const float radius = x.m.node(c, i).r;
    const V3 p_in = x.S.p[ix];
    V3 p = p_in;
    uint32_t hits = 0;
    for (uint32_t n = 0; n < cc.dynamic_collider_count; ++n) {
        const MiyuraDynamicCollider& d = x.f.dynamic_colliders[cc.dynamic_collider_offset + n];
        const float R = radius + d.radius;
        const V3 A = V3{d.point_a.x, d.point_a.y, d.point_a.z};
        const V3 B = V3{d.point_b.x, d.point_b.y, d.point_b.z};
        V3 dp{};
        bool hit = false;
        switch (d.type) {
            case 1: hit = point_sphere(p, A, R, &dp); break;
            case 2: hit = point_capsule(p, A, B, R, &dp); break;
            case 3: hit = point_plane(p, A, B, R, &dp); break;  // point_b 为世界法向
            case 4: hit = point_ellipsoid(p, A, B, R, &dp); break;
            case 5: hit = point_aabb(p, A, B, R, &dp); break;
            default: break;
        }
        if (hit) {
            p = add(p, dp);
            ++hits;
            if (d.friction < x.S.friction[ix]) x.S.friction[ix] = d.friction;  // 末段：严格小于才取，相等保持原值
        }
    }
    x.S.p[ix] = p;
    if (hits != 0 && x.first_zero(c)) x.S.p_prev[ix] = add(x.S.p_prev[ix], sub(p, p_in));
    x.S.hit_count[ix] = x.S.hit_count[ix] + static_cast<float>(hits);
    x.count(c, ST_POINT_DYNAMIC, hits);  // #0
}

}  // namespace miyura
