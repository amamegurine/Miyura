// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"

namespace tu2 {

// A scene with every object kind: two chains (one with an override), two colliders, one open-grid sheet with
// column attach optional.
struct AllKinds {
    ModelBuilder mb;
    std::vector<float> rest;
    std::vector<uint32_t> nf;
    std::vector<MiyuraSheetColumnAttach> ca;
    MiyuraSheetDesc sd{};
    bool sheet = true, attach = false;

    AllKinds() {
        mb.desc.root_transform_slot_count = 3u;
        mb.desc.collider_transform_slot_count = 2u;
        mb.add_hanging_chain(5, 0.05f, 0);
        mb.add_hanging_chain(3, 0.05f, 1);
        mb.colliders.push_back(default_capsule_collider(0, 0xFFFFFFFFu, 0.0f, 0.0f, 0.0f, 0.0f, -0.3f, 0.0f, 0.05f));
        mb.colliders.push_back(default_sphere_collider(1, 0x3u, 0.1f, -0.2f, 0.0f, 0.04f));
        MiyuraColliderOverride ov{};
        ov.struct_size = sizeof ov;
        ov.collider_index = 1u;
        ov.flags = MIYURA_COLL_OVR_TIGHTEN_RADIUS;
        ov.radius_scale = 0.9f;
        mb.overrides[0].push_back(ov);
        const uint32_t C = 4u, R = 3u;
        rest.assign(static_cast<size_t>(C) * R * 3u, 0.0f);
        nf.assign(static_cast<size_t>(C) * R, 0u);
        for (uint32_t r = 0; r < R; ++r)
            for (uint32_t c = 0; c < C; ++c) {
                const size_t i = static_cast<size_t>(r) * C + c;
                rest[i * 3u + 0u] = 0.04f * static_cast<float>(c);
                rest[i * 3u + 1u] = -0.06f * static_cast<float>(r);
                rest[i * 3u + 2u] = 0.1f;
                if (r == 0u) nf[i] = MIYURA_SHEET_NODE_FLAG_PINNED;
            }
        sd.struct_size = sizeof sd;
        sd.topology_kind = MIYURA_SHEET_TOPO_OPEN_GRID;
        sd.binding_mode = MIYURA_SHEET_BIND_BONE_LATTICE;
        sd.subdiv_level = 1u;
        sd.flags = MIYURA_SHEET_FLAG_GRAVITY;
        sd.col_count = C;
        sd.row_count = R;
        sd.xpbd_iterations = 4u;
        sd.root_transform_slot = 2;
        sd.ref_frame_slot = -1;
        sd.collision_layer_mask = 0xFFFFFFFFu;
        sd.area_density = 0.2f;
        sd.warp_compliance = 5.0e-6f;
        sd.weft_compliance = 1.5e-5f;
        sd.shear_compliance = 3.0e-4f;
        sd.bend_compliance = 1.0e-2f;
        sd.edge_bend_boost = 1.0f;
        sd.damping_rate = 2.5f;
        sd.gravity_scale = 1.0f;
        sd.root_linear_inertia_scale = 1.0f;
        sd.root_angular_inertia_scale = 1.0f;
        sd.thickness = 0.004f;
        sd.surface_friction = 0.1f;
        sd.max_speed_mps = 12.0f;
        ca.assign(C, MiyuraSheetColumnAttach{});
        for (uint32_t c = 0; c < C; ++c) {
            ca[c].struct_size = sizeof(MiyuraSheetColumnAttach);
            ca[c].transform_slot = 2;
            for (int e = 0; e < 16; ++e) ca[c].root_in_slot_rest[e] = (e % 5 == 0) ? 1.0f : 0.0f;
        }
    }
    const MiyuraModelDesc& desc() {
        mb.finalize();
        rest_ptrs();
        mb.desc.sheet_count = sheet ? 1u : 0u;
        mb.desc.sheets = sheet ? &sd : nullptr;
        return mb.desc;
    }
    void rest_ptrs() {
        sd.rest_positions_xyz = rest.data();
        sd.node_flags = nf.data();
        sd.column_attach = attach ? ca.data() : nullptr;
    }
};


// Frame k for AllKinds: three root slots, two collider slots, all moving.
inline void all_kinds_frame(FrameBuilder& fb, uint32_t k) {
    const float t = static_cast<float>(k);
    fb.roots[0] = mat_rot_y(0.05 * k, 0.01f * t, 0.0f, 0.0f);
    fb.roots[1] = mat_rot_z(0.04 * k, 0.1f, 0.005f * t, 0.0f);
    fb.roots[2] = mat_rot_y(-0.03 * k, -0.1f, 0.0f, 0.004f * t);
    fb.coll_mats[0] = mat_translate(0.002f * t, 0.0f, 0.0f);
    fb.coll_mats[1] = mat_translate(0.0f, 0.0f, 0.003f * t);
    fb.finalize();
}

}  // namespace tu2
