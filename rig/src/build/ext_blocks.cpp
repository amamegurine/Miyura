// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>

#include "build/build_internal.h"

namespace miyura_rig {

uint32_t chain_word(const Preset& p, uint32_t e, uint32_t f) {
    const ExtField& fd = ext_def(e).chain_fields[f];
    return (p.ext_set[e] & (1u << f)) ? p.ext_val[e][f] : ext_encode(fd, fd.def);
}

namespace {

constexpr uint32_t kNone = 0xFFFFFFFFu;
constexpr uint32_t kRecBytes[kRigExtCount] = {32u, 36u, 20u, 28u};  // X2 link, X5, X9, X12 records

uint32_t inst_word(const ExtSettings& s, uint32_t e, uint32_t f) {
    const ExtField& fd = ext_def(e).inst_fields[f];
    return (s.inst_set[e] & (1u << f)) ? s.inst_val[e][f] : ext_encode(fd, fd.def);
}

// Writes the chain fields of preset p into a record starting at word w0 (record offsets are bytes).
void put_chain_fields(const Preset& p, uint32_t e, std::vector<uint32_t>& w, size_t w0) {
    const ExtDef& d = ext_def(e);
    for (uint32_t f = 0; f < d.chain_field_count; ++f) w[w0 + d.chain_fields[f].offset / 4u] = chain_word(p, e, f);
}

void put_inst_fields(const ExtSettings& s, uint32_t e, std::vector<uint32_t>& w) {
    const ExtDef& d = ext_def(e);
    for (uint32_t f = 0; f < d.inst_field_count; ++f) w[d.inst_fields[f].offset / 4u] = inst_word(s, e, f);
}

// Builds the block of registry entry e. Returns whether the block is non-neutral; chain_bits gets one bit per core
// chain whose record is non-neutral.
bool make_block(uint32_t e, const ModelInputs& in, const std::vector<ChainTopo>& chains, bool autofill, BuiltModel& m,
                std::vector<uint32_t>& w, std::vector<uint8_t>& chain_nn) {
    const PresetSet& ps = *in.presets;
    const ExtSettings& s = *in.ext;
    const uint32_t M = m.chain_count;
    chain_nn.assign(M, 0u);
    auto preset_of = [&](uint32_t c) -> const Preset& { return body_preset(ps, m, m.bodies[c]); };
    switch (ext_def(e).id) {
        case 2u: {  // X2: the links in effect (declared, PMX joints, automatic), rest distances from the build
            const uint32_t L = static_cast<uint32_t>(m.x2_links.size()), P = static_cast<uint32_t>(m.x2_rest.size());
            w.assign(4u + 8u * L + P, 0u);
            w[0] = 16u + 32u * L + 4u * P;
            put_inst_fields(s, e, w);
            w[2] = L;
            w[3] = P;
            for (uint32_t l = 0; l < L; ++l) {
                const BuiltModel::X2Eff& x = m.x2_links[l];
                const size_t r = 4u + 8u * l;
                w[r] = x.core_a;
                w[r + 1u] = x.core_b;
                w[r + 2u] = x.link.first;
                w[r + 3u] = x.link.n;
                std::memcpy(&w[r + 4u], &x.link.k, 4u);
                std::memcpy(&w[r + 5u], &x.link.rho, 4u);
                chain_nn[x.core_a] = 1u;
                chain_nn[x.core_b] = 1u;
            }
            if (P) std::memcpy(&w[4u + 8u * L], m.x2_rest.data(), 4u * P);
            return L > 0u;
        }
        case 5u: {
            // Sheets take records, after the chains', where the core moves them with the body (never a v2 asset): all of
            // them or none, as word 2 says.
            bool moving = false;
            for (const MiyuraSheetDesc& d : m.core_sheets) moving = moving || (d.flags & MIYURA_SHEET_FLAG_MOVING_BODY) != 0u;
            const uint32_t S = moving ? m.sheet_count : 0u;
            w.assign(4u + 9u * (M + S), 0u);
            w[0] = 16u + 36u * (M + S);
            w[1] = M;
            w[2] = S;
            bool any = false;
            for (uint32_t c = 0; c < M; ++c) {
                const size_t r = 4u + 9u * c;
                put_chain_fields(preset_of(c), e, w, r);
                if (autofill && preset_of(c).ext_set[e] == 0u) x5_auto_record(in, &w[r]);  // rule v1
                // reference: the root slot of the chain's reference bone
                w[r + 6u] = (c < m.x5_ref_slot.size() && m.x5_ref_slot[c] >= 0) ? static_cast<uint32_t>(m.x5_ref_slot[c]) : kNone;
                const bool neutral = w[r] == 0xBF800000u && w[r + 1u] == 0xBF800000u && w[r + 2u] == 0xBF800000u &&
                                     w[r + 3u] == 0u && w[r + 6u] == kNone && w[r + 7u] == 0u;
                chain_nn[c] = neutral ? 0u : 1u;
                any = any || !neutral;
            }
            for (uint32_t k = 0; k < S; ++k) {
                const size_t r = 4u + 9u * (M + k);
                if ((m.core_sheets[k].flags & MIYURA_SHEET_FLAG_MOVING_BODY) != 0u) {
                    put_chain_fields(preset_of(M + k), e, w, r);  // as a chain of its preset would
                    if (autofill && preset_of(M + k).ext_set[e] == 0u) x5_auto_record(in, &w[r]);
                } else {
                    w[r] = w[r + 1u] = w[r + 2u] = 0xBF800000u;  // neutral: inherit
                }
                w[r + 3u] = 0u;  // reference bones are chosen per chain only
                w[r + 6u] = kNone;
                any = any || !(w[r] == 0xBF800000u && w[r + 1u] == 0xBF800000u && w[r + 2u] == 0xBF800000u && w[r + 7u] == 0u);
            }
            return any;
        }
        case 9u: {
            w.assign(4u + 5u * M, 0u);
            w[0] = 16u + 20u * M;
            w[1] = M;
            put_inst_fields(s, e, w);
            X9Auto xa;
            if (autofill) x9_auto(in, chains, m, xa);  // rule v1
            m.x9_auto.assign(M, 0u);
            m.x9_pairs_estimate = xa.estimate;
            m.x9_degraded = xa.degraded;
            m.x9_merged = xa.merged;
            for (uint32_t c = 0; c < M; ++c) {
                const size_t r = 4u + 5u * c;
                put_chain_fields(preset_of(c), e, w, r);
                if (autofill && xa.has[c]) {
                    w[r] = xa.group[c];
                    w[r + 1u] = xa.collide[c];
                    w[r + 3u] = xa.flags[c];
                    m.x9_auto[c] = 1u;
                }
                chain_nn[c] = (w[r] | w[r + 1u]) != 0u ? 1u : 0u;
            }
            // non-neutral when some chain wants to collide with a group another chain belongs to
            for (uint32_t a = 0; a < M; ++a) {
                const uint32_t want = w[4u + 5u * a + 1u];
                if (want == 0u) continue;
                for (uint32_t b = 0; b < M; ++b)
                    if (b != a && (want & w[4u + 5u * b]) != 0u) return true;
            }
            return false;
        }
        case 12u: {
            w.assign(4u, 0u);
            bool any = false;
            uint32_t n = 0;
            m.x12_auto.assign(M, 0u);
            for (uint32_t c = 0; c < M; ++c) {
                const Preset& p = preset_of(c);
                uint32_t rec[7];
                const bool rule = autofill && x12_auto_record(in, chains, m, c, rec);  // rule v1
                if (p.ext_set[e] == 0u && !rule) continue;  // records for chains whose preset writes x12, or the rule's
                const size_t r = w.size();
                w.resize(r + 7u, 0u);
                w[r] = c;
                put_chain_fields(p, e, w, r);
                if (rule) {
                    for (uint32_t k = 0; k < 7u; ++k) w[r + k] = rec[k];
                    m.x12_auto[c] = 1u;
                }
                const bool nn = w[r + 1u] != 0u && w[r + 2u] != 0u;  // mode and flags
                chain_nn[c] = nn ? 1u : 0u;
                any = any || nn;
                ++n;
            }
            w[0] = 16u + 28u * n;
            w[1] = n;
            return any;
        }
        default: return false;
    }
}

// Core refusal of an extension block -> preset field path.
void map_ext_error(const BuiltModel& m, const PresetSet& ps, const std::vector<ChainTopo>& chains, const Skeleton& sk,
                   const MiyuraErrorInfo& ei, MiyuraStatus st, Error& err) {
    err = Error();
    err.code = CODE_OUT_OF_RANGE;
    err.object_kind = OBJ_MODEL;
    err.core_status = static_cast<int32_t>(st);
    if (ei.stage != MIYURA_STAGE_EXTENSION || ei.object_index < 0 || static_cast<size_t>(ei.object_index) >= m.ext.size()) {
        err.code = core_detail_code(st, CODE_CORE_REJECTED);
        return;
    }
    const BuiltModel::ExtBlock& b = m.ext[static_cast<size_t>(ei.object_index)];
    const ExtDef& d = ext_def(b.reg);
    const uint32_t off = ei.field_offset;
    if (off == MIYURA_ERROR_NO_FIELD) return;
    if (off < 16u) {  // header: an instance field
        for (uint32_t f = 0; f < d.inst_field_count; ++f)
            if (d.inst_fields[f].offset == off) err.path = std::string("/extension_params/") + d.key + "/" + d.inst_fields[f].name;
        return;
    }
    const uint32_t rb = kRecBytes[b.reg];
    const uint32_t rec = (off - 16u) / rb, in_rec = (off - 16u) % rb;
    uint32_t core_chain = rec;
    if (b.id == 12u) core_chain = (4u + 7u * rec < b.words.size()) ? b.words[4u + 7u * rec] : kNone;
    // X5 sheet records follow the chain records, as the sheet bodies follow the chain bodies
    if (b.id == 2u || core_chain >= m.chain_count + (b.id == 5u ? m.sheet_count : 0u)) return;
    const BuiltBody& body = m.bodies[core_chain];
    const uint32_t rc = body.src_chains[0];
    // a field a retreated cloth preset brought along is that preset's
    int32_t pi = body.preset_index;
    if (body.own_preset >= 0 && rc < chains.size() && chains[rc].preset_index >= 0 &&
        ps.presets[static_cast<size_t>(chains[rc].preset_index)].ext_set[b.reg] != 0u)
        pi = chains[rc].preset_index;
    err.object_kind = OBJ_PRESET;
    err.object_index = pi;
    err.chain_index = static_cast<int32_t>(rc);
    if (rc < chains.size() && !chains[rc].bones.empty()) {
        err.bone_index = static_cast<int32_t>(chains[rc].bones[0]);
        err.bone_name = sk.bones[chains[rc].bones[0]].name;
    }
    err.path = "/presets/" + std::to_string(pi) + "/extensions/" + d.key;
    for (uint32_t f = 0; f < d.chain_field_count; ++f)
        if (d.chain_fields[f].offset == in_rec) err.path += std::string("/") + d.chain_fields[f].name;
}

}  // namespace

float preset_x5_blend(const Preset& p) {
    constexpr uint32_t e = 1u, f = 3u;  // registry index of X5, its blend_weight field
    if ((p.ext_set[e] & (1u << f)) == 0u) return 0.0f;
    float v;
    std::memcpy(&v, &p.ext_val[e][f], 4u);
    return v;
}

void ext_param_items(const BuiltModel& m, MiyuraExtensionSelect* sel, MiyuraExtensionParams* items) {
    for (size_t i = 0; i < m.ext.size(); ++i) {
        sel[i].id = m.ext[i].id;
        sel[i].version = m.ext[i].version;
        items[i] = MiyuraExtensionParams{};
        items[i].struct_size = sizeof(MiyuraExtensionParams);
        items[i].id = m.ext[i].id;
        items[i].params_bytes = static_cast<uint32_t>(m.ext[i].words.size() * 4u);
        items[i].params = m.ext[i].words.data();
    }
}

bool assemble_extensions(const ModelInputs& in, const std::vector<ChainTopo>& chains, BuiltModel& m, Error& err) {
    m.ext.clear();
    m.chain_ext_mask.assign(m.chain_count, 0u);
    m.nominal_frame_dt = in.nominal_frame_dt;
    if (!in.ext) return true;
    std::vector<uint32_t> w;
    std::vector<uint8_t> nn;
    {
        const uint32_t mode = in.ext->mode[0];  // X2
        const bool autofill = mode == MIYURA_RIG_EXT_MODE_ON ||
                              (mode == MIYURA_RIG_EXT_MODE_INHERIT && ext_def(0).default_mode == MIYURA_RIG_EXT_MODE_ON);
        effective_x2_links(in, chains, mode != MIYURA_RIG_EXT_MODE_OFF, autofill, m);
    }
    for (uint32_t e = 0; e < kRigExtCount; ++e) {
        const uint32_t mode = in.ext->mode[e];
        if (mode == MIYURA_RIG_EXT_MODE_OFF) continue;
        // ON, and INHERIT of an extension whose default is ON, enable it and run the automatic rule;
        // INHERIT of a default-OFF extension enables it only when presets or instance inputs make it non-neutral.
        const bool autofill = mode == MIYURA_RIG_EXT_MODE_ON ||
                              (mode == MIYURA_RIG_EXT_MODE_INHERIT && ext_def(e).default_mode == MIYURA_RIG_EXT_MODE_ON);
        const bool non_neutral = make_block(e, in, chains, autofill, m, w, nn);
        if (!(autofill || non_neutral)) continue;
        BuiltModel::ExtBlock b;
        b.id = ext_def(e).id;
        b.version = ext_def(e).version;
        b.reg = e;
        b.words = w;
        m.ext.push_back(std::move(b));
        for (uint32_t c = 0; c < m.chain_count; ++c)
            if (nn[c]) m.chain_ext_mask[c] |= 1u << (ext_def(e).id - 1u);
    }
    if (m.ext.empty()) return true;

    // Validate the selection with the core (same checks as session creation) and map a refusal to the preset field.
    MiyuraModelDesc md;
    fill_model_desc(m, 0u, nullptr, md);
    MiyuraExtensionSelect sel[kRigExtCount];
    MiyuraExtensionParams items[kRigExtCount];
    ext_param_items(m, sel, items);
    MiyuraExtensionParamSet set{};
    set.struct_size = sizeof set;
    set.count = static_cast<uint32_t>(m.ext.size());
    set.items = items;
    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = MIYURA_PROFILE_VERSION_3;
    ci.run_mode = MIYURA_RUN_MODE_REFERENCE;
    ci.extension_count = set.count;
    ci.extensions = sel;
    ci.model = &md;
    ci.ext_params = &set;
    MiyuraErrorInfo ei{};
    ei.struct_size = sizeof ei;
    MiyuraInstance* inst = nullptr;
    const MiyuraStatus st = miyura_create_ex(&ci, &inst, &ei);
    if (inst) miyura_destroy(inst);
    if (st != MIYURA_OK) {
        map_ext_error(m, *in.presets, chains, *in.sk, ei, st, err);
        return false;
    }
    return true;
}

}  // namespace miyura_rig
