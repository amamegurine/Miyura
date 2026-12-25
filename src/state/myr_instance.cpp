// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "state/myr_instance.h"

#include <cstdlib>
#include <cstring>
#include <new>

#if defined(_WIN32)
#  include <malloc.h>
#endif

namespace miyura {

namespace {

inline size_t align_up(size_t off, size_t align) {
    return (off + (align - 1u)) & ~(align - 1u);
}

inline size_t alloc_field(size_t& cursor, size_t count, size_t elem_size, size_t align) {
    cursor = align_up(cursor, align);
    const size_t off = cursor;
    cursor += count * elem_size;
    return off;
}

uint8_t* alloc_aligned64(size_t bytes) {
    if (bytes == 0u) bytes = 64u;
    const size_t sz = align_up(bytes, 64u);
#if defined(_WIN32)
    return static_cast<uint8_t*>(_aligned_malloc(sz, 64u));
#else
    void* p = nullptr;
    if (posix_memalign(&p, 64u, sz) != 0) return nullptr;
    return static_cast<uint8_t*>(p);
#endif
}

void free_aligned64(uint8_t* p) {
    if (!p) return;
#if defined(_WIN32)
    _aligned_free(p);
#else
    std::free(p);
#endif
}

}  // namespace

StateLayout compute_state_layout(const Model& m) {
    StateLayout ly{};
    size_t cur = 0u;
    const size_t N = m.total_chain_nodes;
    const size_t R = m.root_slot_count;
    const size_t C = m.collider_count;
    const size_t M = m.chain_count;

    // Persistent region
    ly.off_hdr = alloc_field(cur, 1u, sizeof(PersistentHeader), 8u);
    ly.off_p = alloc_field(cur, N, sizeof(V3), 16u);
    ly.off_p_prev = alloc_field(cur, N, sizeof(V3), 16u);
    ly.off_v = alloc_field(cur, N, sizeof(V3), 16u);
    ly.off_prev_seg_dir = alloc_field(cur, N, sizeof(V3), 16u);
    ly.off_mat_out = alloc_field(cur, N, sizeof(M4), 16u);
    ly.off_side_sign = alloc_field(cur, N, sizeof(int8_t), 4u);
    ly.off_prev_root = alloc_field(cur, R, sizeof(M4), 16u);
    ly.off_has_prev_root = alloc_field(cur, R, sizeof(uint8_t), 4u);
    ly.off_coll_prev_a = alloc_field(cur, C, sizeof(V3), 16u);
    ly.off_coll_prev_b = alloc_field(cur, C, sizeof(V3), 16u);
    ly.off_coll_prev_m = alloc_field(cur, C, sizeof(M4), 16u);
    ly.off_coll_has_prev = alloc_field(cur, C, sizeof(uint8_t), 4u);
    if (m.sheet_count > 0u) {
        const size_t SP = m.total_sheet_particles;
        const size_t SB = m.total_sheet_bones;
        ly.off_sheet_p = alloc_field(cur, SP, sizeof(V3), 16u);
        ly.off_sheet_p_prev = alloc_field(cur, SP, sizeof(V3), 16u);
        ly.off_sheet_bone_mat_out = alloc_field(cur, SB, sizeof(M4), 16u);
        ly.off_sheet_contact_flags = alloc_field(cur, SP, sizeof(uint8_t), 4u);
    }
    cur = align_up(cur, 64u);
    ly.persistent_bytes = cur;

    // Scratch & stats region
    ly.off_coll_cur_a = alloc_field(cur, C, sizeof(V3), 16u);
    ly.off_coll_cur_b = alloc_field(cur, C, sizeof(V3), 16u);
    ly.off_coll_cur_m = alloc_field(cur, C, sizeof(M4), 16u);
    ly.off_coll_sub_a0 = alloc_field(cur, C, sizeof(V3), 16u);
    ly.off_coll_sub_b0 = alloc_field(cur, C, sizeof(V3), 16u);
    ly.off_coll_sub_a1 = alloc_field(cur, C, sizeof(V3), 16u);
    ly.off_coll_sub_b1 = alloc_field(cur, C, sizeof(V3), 16u);
    ly.off_coll_sub_m1 = alloc_field(cur, C, sizeof(M4), 16u);
    ly.off_held_prev_a = alloc_field(cur, C, sizeof(V3), 16u);
    ly.off_held_prev_b = alloc_field(cur, C, sizeof(V3), 16u);
    ly.off_held_prev_m = alloc_field(cur, C, sizeof(M4), 16u);
    ly.off_held_sub_a0 = alloc_field(cur, C, sizeof(V3), 16u);
    ly.off_held_sub_b0 = alloc_field(cur, C, sizeof(V3), 16u);
    ly.off_held_sub_a1 = alloc_field(cur, C, sizeof(V3), 16u);
    ly.off_held_sub_b1 = alloc_field(cur, C, sizeof(V3), 16u);
    ly.off_held_sub_m1 = alloc_field(cur, C, sizeof(M4), 16u);
    ly.off_root_target = alloc_field(cur, R, sizeof(M4), 16u);
    ly.off_root_sub0 = alloc_field(cur, R, sizeof(M4), 16u);
    ly.off_root_sub1 = alloc_field(cur, R, sizeof(M4), 16u);
    ly.off_pin_pos = alloc_field(cur, N, sizeof(V3), 16u);
    ly.off_pin_weight = alloc_field(cur, N, sizeof(float), 4u);
    ly.off_pin_active = alloc_field(cur, N, sizeof(uint8_t), 4u);
    ly.off_agg_stats = alloc_field(cur, 1u, sizeof(MiyuraFrameStats), 8u);
    ly.off_chain_stats = alloc_field(cur, M, sizeof(MiyuraFrameStats), 8u);
    if (m.sheet_count > 0u) {
        const size_t SP = m.total_sheet_particles;
        const size_t SB = m.total_sheet_bones;
        const size_t SC = m.total_sheet_constraints;
        const size_t S = m.sheet_count;
        ly.off_sheet_p_sub_start = alloc_field(cur, SP, sizeof(V3), 16u);
        ly.off_sheet_v_est = alloc_field(cur, SP, sizeof(V3), 16u);
        ly.off_sheet_f_ext = alloc_field(cur, SP, sizeof(V3), 16u);
        ly.off_sheet_coll_norm = alloc_field(cur, SP, sizeof(V3), 16u);
        ly.off_sheet_coll_fric = alloc_field(cur, SP, sizeof(float), 4u);
        ly.off_sheet_coll_hit = alloc_field(cur, SP, sizeof(uint8_t), 4u);
        ly.off_sheet_coll_vel = alloc_field(cur, SP, sizeof(V3), 16u);
        ly.off_sheet_carry = alloc_field(cur, SP, sizeof(V3), 16u);
        ly.off_sheet_body_shift = alloc_field(cur, SP, sizeof(V3), 16u);
        ly.off_sheet_lambda = alloc_field(cur, SC, sizeof(float), 4u);
        ly.off_sheet_pin_pos = alloc_field(cur, SB, sizeof(V3), 16u);
        ly.off_sheet_pin_weight = alloc_field(cur, SB, sizeof(float), 4u);
        ly.off_sheet_pin_active = alloc_field(cur, SB, sizeof(uint8_t), 4u);
        ly.off_sheet_stats = alloc_field(cur, S, sizeof(MiyuraFrameStats), 8u);
        ly.off_sheet_cull_lo = alloc_field(cur, SP, sizeof(V3), 16u);
        ly.off_sheet_cull_hi = alloc_field(cur, SP, sizeof(V3), 16u);
        ly.off_sheet_cull_mask = alloc_field(cur, SP, sizeof(uint64_t), 8u);
        ly.off_sheet_tri_blocks = alloc_field(cur, SP, sizeof(SheetTriBlock), 16u);
        ly.off_sheet_box_lo = alloc_field(cur, S, sizeof(V3), 16u);
        ly.off_sheet_box_hi = alloc_field(cur, S, sizeof(V3), 16u);
    }
    cur = align_up(cur, 64u);
    ly.total_bytes = cur;
    return ly;
}

StateView make_state_view(const StateLayout& ly, uint8_t* base) {
    StateView s{};
    auto ptr = [base](size_t off) -> void* { return base + off; };
    s.hdr = static_cast<PersistentHeader*>(ptr(ly.off_hdr));
    s.p = static_cast<V3*>(ptr(ly.off_p));
    s.p_prev = static_cast<V3*>(ptr(ly.off_p_prev));
    s.v = static_cast<V3*>(ptr(ly.off_v));
    s.prev_seg_dir = static_cast<V3*>(ptr(ly.off_prev_seg_dir));
    s.mat_out = static_cast<M4*>(ptr(ly.off_mat_out));
    s.side_sign = static_cast<int8_t*>(ptr(ly.off_side_sign));
    s.prev_root = static_cast<M4*>(ptr(ly.off_prev_root));
    s.has_prev_root = static_cast<uint8_t*>(ptr(ly.off_has_prev_root));
    s.coll_prev_a = static_cast<V3*>(ptr(ly.off_coll_prev_a));
    s.coll_prev_b = static_cast<V3*>(ptr(ly.off_coll_prev_b));
    s.coll_prev_m = static_cast<M4*>(ptr(ly.off_coll_prev_m));
    s.coll_has_prev = static_cast<uint8_t*>(ptr(ly.off_coll_has_prev));
    s.sheet_p = static_cast<V3*>(ptr(ly.off_sheet_p));
    s.sheet_p_prev = static_cast<V3*>(ptr(ly.off_sheet_p_prev));
    s.sheet_bone_mat_out = static_cast<M4*>(ptr(ly.off_sheet_bone_mat_out));
    s.sheet_contact_flags = static_cast<uint8_t*>(ptr(ly.off_sheet_contact_flags));

    s.coll_cur_a = static_cast<V3*>(ptr(ly.off_coll_cur_a));
    s.coll_cur_b = static_cast<V3*>(ptr(ly.off_coll_cur_b));
    s.coll_cur_m = static_cast<M4*>(ptr(ly.off_coll_cur_m));
    s.coll_sub_a0 = static_cast<V3*>(ptr(ly.off_coll_sub_a0));
    s.coll_sub_b0 = static_cast<V3*>(ptr(ly.off_coll_sub_b0));
    s.coll_sub_a1 = static_cast<V3*>(ptr(ly.off_coll_sub_a1));
    s.coll_sub_b1 = static_cast<V3*>(ptr(ly.off_coll_sub_b1));
    s.coll_sub_m1 = static_cast<M4*>(ptr(ly.off_coll_sub_m1));
    s.held_prev_a = static_cast<V3*>(ptr(ly.off_held_prev_a));
    s.held_prev_b = static_cast<V3*>(ptr(ly.off_held_prev_b));
    s.held_prev_m = static_cast<M4*>(ptr(ly.off_held_prev_m));
    s.held_sub_a0 = static_cast<V3*>(ptr(ly.off_held_sub_a0));
    s.held_sub_b0 = static_cast<V3*>(ptr(ly.off_held_sub_b0));
    s.held_sub_a1 = static_cast<V3*>(ptr(ly.off_held_sub_a1));
    s.held_sub_b1 = static_cast<V3*>(ptr(ly.off_held_sub_b1));
    s.held_sub_m1 = static_cast<M4*>(ptr(ly.off_held_sub_m1));
    s.root_target = static_cast<M4*>(ptr(ly.off_root_target));
    s.root_sub0 = static_cast<M4*>(ptr(ly.off_root_sub0));
    s.root_sub1 = static_cast<M4*>(ptr(ly.off_root_sub1));
    s.pin_pos = static_cast<V3*>(ptr(ly.off_pin_pos));
    s.pin_weight = static_cast<float*>(ptr(ly.off_pin_weight));
    s.pin_active = static_cast<uint8_t*>(ptr(ly.off_pin_active));
    s.agg_stats = static_cast<MiyuraFrameStats*>(ptr(ly.off_agg_stats));
    s.chain_stats = static_cast<MiyuraFrameStats*>(ptr(ly.off_chain_stats));
    s.sheet_p_sub_start = static_cast<V3*>(ptr(ly.off_sheet_p_sub_start));
    s.sheet_v_est = static_cast<V3*>(ptr(ly.off_sheet_v_est));
    s.sheet_f_ext = static_cast<V3*>(ptr(ly.off_sheet_f_ext));
    s.sheet_coll_norm = static_cast<V3*>(ptr(ly.off_sheet_coll_norm));
    s.sheet_coll_fric = static_cast<float*>(ptr(ly.off_sheet_coll_fric));
    s.sheet_coll_hit = static_cast<uint8_t*>(ptr(ly.off_sheet_coll_hit));
    s.sheet_coll_vel = static_cast<V3*>(ptr(ly.off_sheet_coll_vel));
    s.sheet_carry = static_cast<V3*>(ptr(ly.off_sheet_carry));
    s.sheet_body_shift = static_cast<V3*>(ptr(ly.off_sheet_body_shift));
    s.sheet_lambda = static_cast<float*>(ptr(ly.off_sheet_lambda));
    s.sheet_pin_pos = static_cast<V3*>(ptr(ly.off_sheet_pin_pos));
    s.sheet_pin_weight = static_cast<float*>(ptr(ly.off_sheet_pin_weight));
    s.sheet_pin_active = static_cast<uint8_t*>(ptr(ly.off_sheet_pin_active));
    s.sheet_stats = static_cast<MiyuraFrameStats*>(ptr(ly.off_sheet_stats));
    s.sheet_cull_lo = static_cast<V3*>(ptr(ly.off_sheet_cull_lo));
    s.sheet_cull_hi = static_cast<V3*>(ptr(ly.off_sheet_cull_hi));
    s.sheet_cull_mask = static_cast<uint64_t*>(ptr(ly.off_sheet_cull_mask));
    s.sheet_tri_blocks = static_cast<SheetTriBlock*>(ptr(ly.off_sheet_tri_blocks));
    s.sheet_box_lo = static_cast<V3*>(ptr(ly.off_sheet_box_lo));
    s.sheet_box_hi = static_cast<V3*>(ptr(ly.off_sheet_box_hi));
    return s;
}

MiyuraStatus create_instance(Model&& m, MiyuraInstance** out_inst) {
    MiyuraInstance* inst = new (std::nothrow) MiyuraInstance();
    if (!inst) return MIYURA_ERR_OUT_OF_MEMORY;

    inst->model = static_cast<Model&&>(m);
    inst->layout = compute_state_layout(inst->model);
    inst->block = alloc_aligned64(inst->layout.total_bytes);
    if (!inst->block) {
        delete inst;
        return MIYURA_ERR_OUT_OF_MEMORY;
    }
    std::memset(inst->block, 0, inst->layout.total_bytes);
    {
        const Model& mm = inst->model;
        const size_t stats = (1u + static_cast<size_t>(mm.chain_count) + mm.sheet_count) * sizeof(MiyuraFrameStats);
        inst->rollback_stats_off = align_up(inst->layout.persistent_bytes, 64u);
        inst->rollback_normals_off = align_up(inst->rollback_stats_off + stats, 64u);
        const size_t total = inst->rollback_normals_off +
                             static_cast<size_t>(mm.total_surface_mesh_particles) * 3u * sizeof(float) + 64u;
        inst->rollback_bytes = align_up(total, 64u);
        inst->rollback = alloc_aligned64(total);
        if (!inst->rollback) {
            free_aligned64(inst->block);
            delete inst;
            return MIYURA_ERR_OUT_OF_MEMORY;
        }
        std::memset(inst->rollback, 0, total);
    }

    // Initialize default identities for root/collider matrices and stats headers
    StateView S = make_state_view(inst->layout, inst->block);
    for (uint32_t r = 0; r < inst->model.root_slot_count; ++r) {
        S.prev_root[r] = m4_identity();
        S.root_target[r] = m4_identity();
        S.root_sub0[r] = m4_identity();
        S.root_sub1[r] = m4_identity();
    }
    for (uint32_t k = 0; k < inst->model.collider_count; ++k) {
        S.coll_prev_m[k] = m4_identity();
        S.coll_cur_m[k] = m4_identity();
        S.coll_sub_m1[k] = m4_identity();
    }
    for (uint32_t n = 0; n < inst->model.total_chain_nodes; ++n) {
        S.mat_out[n] = m4_identity();
    }
    for (uint32_t b = 0; b < inst->model.total_sheet_bones; ++b) {
        S.sheet_bone_mat_out[b] = m4_identity();
    }

    S.agg_stats->struct_size = sizeof(MiyuraFrameStats);
    S.agg_stats->body_index = -1;
    S.agg_stats->body_kind = MIYURA_BODY_KIND_ALL;
    S.agg_stats->active_chain_nodes = inst->model.total_chain_nodes;
    S.agg_stats->active_sheet_particles = inst->model.total_sheet_particles;
    S.agg_stats->active_colliders = inst->model.collider_count;
    for (uint32_t c = 0; c < inst->model.chain_count; ++c) {
        S.chain_stats[c].struct_size = sizeof(MiyuraFrameStats);
        S.chain_stats[c].body_index = static_cast<int32_t>(c);
        S.chain_stats[c].body_kind = MIYURA_BODY_KIND_CHAIN;
        S.chain_stats[c].active_chain_nodes = inst->model.chains[c].node_count;
        S.chain_stats[c].active_colliders = inst->model.collider_count;
    }
    for (uint32_t s = 0; s < inst->model.sheet_count; ++s) {
        S.sheet_stats[s].struct_size = sizeof(MiyuraFrameStats);
        S.sheet_stats[s].body_index = static_cast<int32_t>(s);
        S.sheet_stats[s].body_kind = MIYURA_BODY_KIND_SHEET;
        S.sheet_stats[s].active_sheet_particles = inst->model.sheets[s].particle_count;
        S.sheet_stats[s].active_colliders = inst->model.collider_count;
    }

    *out_inst = inst;
    return MIYURA_OK;
}

void destroy_instance(MiyuraInstance* inst) {
    if (!inst) return;
    free_aligned64(inst->block);
    inst->block = nullptr;
    free_aligned64(inst->rollback);
    inst->rollback = nullptr;
    if (inst->update_work_free) inst->update_work_free(inst->update_work);
    inst->update_work = nullptr;
    delete inst;
}

}  // namespace miyura
