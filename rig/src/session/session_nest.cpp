// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "common/hostconv.h"
#include "session/session.h"

namespace miyura_rig {

namespace {

M4 input_of(const MiyuraRigSession& s, int32_t bone) {
    return m4_from_f(&s.nest_in[static_cast<size_t>(s.nest_bone_in[static_cast<size_t>(bone)]) * 16u]);
}

uint32_t body_of(const BuiltModel& m, const OutRow& o) {
    return o.body_kind == MIYURA_BODY_KIND_CHAIN ? o.body_index : m.chain_count + o.body_index;
}

// What a snapshot of a nested session carries after the core's bytes: E of every slot, then this.
struct Trailer {
    uint32_t slots;
    uint32_t has_E;
    char mark[8];
};
constexpr char kMark[8] = {'M', 'Y', 'R', 'G', 'N', 'E', 'S', 'T'};
constexpr size_t kSlotBytes = 12u * sizeof(double);

}  // namespace

void nest_create(MiyuraRigSession& s, const Skeleton& sk) {
    const BuiltModel& m = s.model;
    const size_t nb = sk.bones.size(), nr = m.out_rows.size(), ns = m.root_slot_bone.size();
    s.nest_parent.resize(nb);
    for (size_t b = 0; b < nb; ++b) s.nest_parent[b] = sk.bones[b].parent;
    std::vector<int32_t> row_of(nb, -1);
    for (size_t i = 0; i < nr; ++i) row_of[m.out_rows[i].bone] = static_cast<int32_t>(i);
    s.nest_anc.assign(nb, -1);
    std::vector<uint32_t> depth(nb, 0u);
    for (size_t b = 0; b < nb; ++b)
        for (int32_t x = static_cast<int32_t>(b); x >= 0; x = s.nest_parent[static_cast<size_t>(x)]) {
            if (s.nest_anc[b] < 0) s.nest_anc[b] = row_of[static_cast<size_t>(x)];
            ++depth[b];
        }
    s.nest_bone_in.assign(nb, -1);
    s.nest_bone.clear();
    auto need = [&](int32_t b) {
        if (b < 0 || s.nest_bone_in[static_cast<size_t>(b)] >= 0) return;
        s.nest_bone_in[static_cast<size_t>(b)] = static_cast<int32_t>(s.nest_bone.size());
        s.nest_bone.push_back(static_cast<uint32_t>(b));
    };
    auto need_row = [&](int32_t a) {
        if (a >= 0) need(static_cast<int32_t>(m.out_rows[static_cast<size_t>(a)].bone));
    };
    for (size_t i = 0; i < nr; ++i) {
        const int32_t b = static_cast<int32_t>(m.out_rows[i].bone), p = s.nest_parent[static_cast<size_t>(b)];
        need(b);
        need(p);
        if (p >= 0) need_row(s.nest_anc[static_cast<size_t>(p)]);
    }
    for (size_t k = 0; k < ns; ++k) need_row(s.nest_anc[m.root_slot_bone[k]]);
    s.nest_in.assign(s.nest_bone.size() * 16u, 0.0f);
    s.nest_order.resize(nr);
    for (size_t i = 0; i < nr; ++i) s.nest_order[i] = static_cast<uint32_t>(i);
    std::stable_sort(s.nest_order.begin(), s.nest_order.end(),
                     [&](uint32_t a, uint32_t b) { return depth[m.out_rows[a].bone] < depth[m.out_rows[b].bone]; });
    s.nest_slot.assign(ns, 0u);
    s.nest_row.assign(nr, 0u);
    s.nest_E.assign(ns, M4());
    s.nest_shown.assign(nr, M4());
    s.nest_pose.assign(nr, M4());
    nest_activate(s);
}

void nest_activate(MiyuraRigSession& s) {
    const BuiltModel& m = s.model;
    auto moving = [&](uint32_t body) {
        return body < m.chain_count ? (m.core_chains[body].flags & MIYURA_CHAIN_FLAG_MOVING_BODY) != 0u
                                    : (m.core_sheets[body - m.chain_count].flags & MIYURA_SHEET_FLAG_MOVING_BODY) != 0u;
    };
    s.nested = false;
    // A slot is carried when a moving body uses it and none of its users owns the row it would be carried with (a chain
    // anchored on its own first bone would feed on itself).
    for (size_t k = 0; k < s.nest_slot.size(); ++k) {
        const int32_t a = s.nest_anc[m.root_slot_bone[k]];
        bool used = false, own = false;
        auto user = [&](uint32_t body, int32_t slot) {
            if (a < 0 || slot != static_cast<int32_t>(k)) return;
            used = used || moving(body);
            own = own || body == body_of(m, m.out_rows[static_cast<size_t>(a)]);
        };
        for (uint32_t c = 0; c < m.chain_count; ++c) user(c, m.core_chains[c].root_transform_slot);
        for (uint32_t h = 0; h < m.sheet_count; ++h) {
            user(m.chain_count + h, m.core_sheets[h].root_transform_slot);
            if (h < m.sheet_col_attach.size())
                for (const MiyuraSheetColumnAttach& col : m.sheet_col_attach[h]) user(m.chain_count + h, col.transform_slot);
        }
        s.nest_slot[k] = used && !own ? 1u : 0u;
        s.nested = s.nested || s.nest_slot[k] != 0u;
    }
    for (size_t i = 0; i < s.nest_row.size(); ++i) {
        const OutRow& o = m.out_rows[i];
        const int32_t p = s.nest_parent[o.bone];
        const int32_t a = p >= 0 ? s.nest_anc[static_cast<size_t>(p)] : -1;
        const bool on = o.parent_row < 0 && o.anchor_slot >= 0 && a >= 0 &&
                        body_of(m, m.out_rows[static_cast<size_t>(a)]) != body_of(m, o) && moving(body_of(m, o));
        s.nest_row[i] = on ? 1u : 0u;
        s.nested = s.nested || on;
    }
}

void nest_carry(MiyuraRigSession& s) {
    for (size_t k = 0; k < s.nest_slot.size(); ++k) {
        if (!s.nest_slot[k]) continue;
        const size_t a = static_cast<size_t>(s.nest_anc[s.model.root_slot_bone[k]]);
        const M4 A = input_of(s, static_cast<int32_t>(s.model.out_rows[a].bone));
        float* dst = &s.root_m[k * 16u];
        const M4 out = m4_mul(m4_mul(A, s.nest_E[k]), m4_mul(m4_rigid_inv(A), m4_from_f(dst)));
        for (int e = 0; e < 12; ++e) dst[e] = to_f32(out.m[e]);
    }
}

M4 nest_displayed_parent(const MiyuraRigSession& s, uint32_t bone) {
    const int32_t p = s.nest_parent[bone];
    if (p < 0) return M4();
    const int32_t a = s.nest_anc[static_cast<size_t>(p)];
    if (a < 0) return input_of(s, p);
    const int32_t ab = static_cast<int32_t>(s.model.out_rows[static_cast<size_t>(a)].bone);
    if (ab == p) return s.nest_shown[static_cast<size_t>(a)];
    return m4_mul(s.nest_shown[static_cast<size_t>(a)], m4_mul(m4_rigid_inv(input_of(s, ab)), input_of(s, p)));
}

M4 nest_show(MiyuraRigSession& s, size_t row, const M4& parent, const M4& local) {
    const OutRow& o = s.model.out_rows[row];
    M4 h = local;
    // A host writes the location of sheet bones; a chain bone keeps the input pose's.
    if (o.body_kind != MIYURA_BODY_KIND_SHEET) {
        const int32_t b = static_cast<int32_t>(o.bone), p = s.nest_parent[o.bone];
        const M4 in = p < 0 ? input_of(s, b) : m4_mul(m4_rigid_inv(input_of(s, p)), input_of(s, b));
        h.m[3] = in.m[3];
        h.m[7] = in.m[7];
        h.m[11] = in.m[11];
    }
    s.nest_shown[row] = m4_mul(parent, h);
    return h;
}

double nest_commit(MiyuraRigSession& s) {
    double moved = 0.0;
    for (size_t k = 0; k < s.nest_slot.size(); ++k) {
        if (!s.nest_slot[k]) continue;
        const size_t a = static_cast<size_t>(s.nest_anc[s.model.root_slot_bone[k]]);
        const M4 E = m4_mul(m4_rigid_inv(input_of(s, static_cast<int32_t>(s.model.out_rows[a].bone))), s.nest_shown[a]);
        moved = std::max(moved, len3(m4_pos(E) - m4_pos(s.nest_E[k])));
        s.nest_E[k] = E;
    }
    s.nest_has_E = true;
    return moved;
}

size_t nest_bytes(const MiyuraRigSession& s) { return s.nested ? s.nest_E.size() * kSlotBytes + sizeof(Trailer) : 0u; }

void nest_save(const MiyuraRigSession& s, uint8_t* dst) {
    for (const M4& E : s.nest_E) {
        std::memcpy(dst, E.m, kSlotBytes);
        dst += kSlotBytes;
    }
    Trailer t{static_cast<uint32_t>(s.nest_E.size()), s.nest_has_E ? 1u : 0u, {}};
    std::memcpy(t.mark, kMark, sizeof kMark);
    std::memcpy(dst, &t, sizeof t);
}

bool nest_split(const uint8_t* buf, size_t size, size_t& bytes) {
    bytes = 0u;
    Trailer t{};
    if (size < sizeof t) return true;
    std::memcpy(&t, buf + size - sizeof t, sizeof t);
    if (std::memcmp(t.mark, kMark, sizeof kMark) != 0) return true;
    if (t.slots > (size - sizeof t) / kSlotBytes) return false;
    bytes = t.slots * kSlotBytes + sizeof t;
    for (size_t at = size - bytes; at < size - sizeof t; at += sizeof(double)) {
        double v = 0.0;
        std::memcpy(&v, buf + at, sizeof v);
        if (!std::isfinite(v)) return false;
    }
    return true;
}

void nest_load(MiyuraRigSession& s, const uint8_t* src, size_t bytes) {
    if (!s.nested) return;
    s.nest_has_E = false;  // a snapshot without E: the roots start from the input pose for one step
    if (bytes != nest_bytes(s)) return;
    for (M4& E : s.nest_E) {
        std::memcpy(E.m, src, kSlotBytes);
        src += kSlotBytes;
    }
    Trailer t{};
    std::memcpy(&t, src, sizeof t);
    s.nest_has_E = t.has_E != 0u;
}

}  // namespace miyura_rig
