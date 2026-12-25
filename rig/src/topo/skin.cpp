// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "topo/rigmodel.h"

namespace miyura_rig {

bool build_skin(const HostConvention& conv, const Skeleton& sk, const MiyuraRigSkinDesc& in, SkinData& out, Error& err) {
    auto fail = [&](uint32_t code) {
        err = Error();
        err.code = code;
        err.object_kind = OBJ_MODEL;
        return false;
    };
    if (in.vertex_count == 0 || !in.positions || !in.weight_offsets || !in.weight_bones || !in.weights)
        return fail(CODE_EMPTY_VALUE);
    if (in.vertex_count > 20000000u) return fail(CODE_LIMIT_EXCEEDED);
    const uint32_t n = in.vertex_count;
    const uint32_t nb = static_cast<uint32_t>(sk.bones.size());
    SkinData s;
    s.vertex_count = n;
    s.pos.resize(static_cast<size_t>(n) * 3);
    for (uint32_t v = 0; v < n; ++v) {
        double p[3], o[3];
        for (int k = 0; k < 3; ++k) {
            p[k] = read_element(conv, in.positions, static_cast<size_t>(v) * 3 + static_cast<size_t>(k));
            if (!finite_d(p[k])) return fail(CODE_NON_FINITE_INPUT);
        }
        convert_point_d(conv, p, o);
        for (int k = 0; k < 3; ++k) s.pos[static_cast<size_t>(v) * 3 + static_cast<size_t>(k)] = to_f32(o[k]);
    }
    s.offsets.assign(in.weight_offsets, in.weight_offsets + (static_cast<size_t>(n) + 1));
    if (s.offsets[0] != 0) return fail(CODE_BAD_INDEX);
    for (uint32_t v = 0; v < n; ++v)
        if (s.offsets[v + 1] < s.offsets[v]) return fail(CODE_BAD_INDEX);
    const uint32_t total = s.offsets[n];
    if (total > 200000000u) return fail(CODE_LIMIT_EXCEEDED);
    s.bones.assign(in.weight_bones, in.weight_bones + total);
    s.weights.assign(in.weights, in.weights + total);
    for (uint32_t i = 0; i < total; ++i) {
        if (s.bones[i] >= nb) return fail(CODE_BAD_BONE_INDEX);
        if (!finite_f(s.weights[i])) return fail(CODE_NON_FINITE_INPUT);
    }
    s.valid = true;
    out = std::move(s);
    return true;
}

}  // namespace miyura_rig
